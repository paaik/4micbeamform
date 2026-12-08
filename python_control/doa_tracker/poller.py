"""Poll direction of arrival from the XVF3800 and publish snapshots to the other modules."""

from __future__ import annotations

import collections
import copy
import logging
import math
import threading
import time

from .transport import Transport, TransportError, open_transport

log = logging.getLogger(__name__)

CONFIRM_SPREAD_DEG = 22.0
FRESH_ACQUIRE_GAP_S = 0.75
SNAP_JUMP_DEG = 30.0

BEAM_NAMES = ("Beam 1", "Beam 2", "Free-running", "Auto-select")

SIGNAL_CATEGORIES = {
    0: "silence",
    1: "mic",
    2: "unpacked mic",
    3: "mic + gain/delay",
    4: "reference 16 kHz",
    5: "reference + delay",
    6: "processed beam",
    7: "AEC residual / ASR",
    8: "user output",
    9: "post SHF",
    10: "reference at interface rate",
    11: "mic + gain",
    12: "reference + gain/delay",
}

BEAM_SOURCES = {0: "focused 0", 1: "focused 1", 2: "scanning", 3: "automatic"}


def num(value):
    if value is None:
        return None
    value = float(value)
    if math.isnan(value) or math.isinf(value):
        return None
    return value


def degrees(radians):
    value = num(radians)
    if value is None:
        return None
    return math.degrees(value) % 360.0


def wrap180(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


def circular_mean_deg(angles: list[float]) -> float:
    sin_sum = sum(math.sin(math.radians(a)) for a in angles)
    cos_sum = sum(math.cos(math.radians(a)) for a in angles)
    if sin_sum * sin_sum + cos_sum * cos_sum < 1e-12:
        return angles[-1] % 360.0
    return math.degrees(math.atan2(sin_sum, cos_sum)) % 360.0


def route_label(pair):
    category, source = int(pair[0]), int(pair[1])
    name = SIGNAL_CATEGORIES.get(category, "category {}".format(category))
    if category == 6:
        source_name = BEAM_SOURCES.get(source, str(source))
    elif category in (1, 2, 3, 11):
        source_name = "mic {}".format(source)
    else:
        source_name = str(source)
    return {"category": category, "source": source, "label": "{} {}".format(name, source_name)}


INFO_ONCE = (
    ("VERSION", "firmware", lambda v: [int(x) for x in v]),
    ("BLD_MSG", "build_msg", str),
    ("AEC_NUM_MICS", "mic_count", lambda v: int(v[0])),
    ("AEC_MIC_ARRAY_TYPE", "array_type", lambda v: int(v[0])),
    ("AEC_MIC_ARRAY_GEO", "mics", lambda v: [
        [num(v[i]), num(v[i + 1]), num(v[i + 2])] for i in range(0, len(v), 3)
    ]),
)

INFO_LIVE = (
    ("USB_BIT_DEPTH", "usb_bit_depth", lambda v: [int(x) for x in v]),
    ("I2S_INACTIVE", "i2s_inactive", lambda v: int(v[0])),
    ("AUDIO_MGR_OP_L", "output_l", route_label),
    ("AUDIO_MGR_OP_R", "output_r", route_label),
    ("AEC_FIXEDBEAMSELEVATION_VALUES", "fixed_elevation_deg", lambda v: [degrees(x) for x in v]),
)

FAST_EXTRAS = ("AUDIO_MGR_SELECTED_AZIMUTHS",)


CONTROL_MODES = ("auto", "respeaker_doa", "default_doa", "drone_4mic", "yolo")
CONTROL_MODE_LABELS = {
    "auto": "Auto Dual-Beam",
    "respeaker_doa": "Speech Focus",
    "default_doa": "Default DOA",
    "drone_4mic": "4-Mic Drone Beam",
    "yolo": "YOLOv8 Pan+Tilt",
}


class SharedState:
    """Latest snapshot plus module status, with a way to wait for the next update."""

    def __init__(self, camera_lock: bool = False, control_mode: str | None = None):
        self._cond = threading.Condition()
        self._snapshot = {"seq": 0, "t": 0.0, "ok": False, "error": "Starting", "tracked_deg": None}
        self._modules = {}
        if control_mode in CONTROL_MODES:
            mode = control_mode
        else:
            mode = "yolo" if camera_lock else "auto"
        self._controls = {
            "control_mode": mode,
            "camera_lock": mode == "yolo",
        }
        self._routing_mode: str | None = None

    def routing_mode(self) -> str | None:
        with self._cond:
            return self._routing_mode

    def set_routing_mode(self, mode: str | None) -> None:
        with self._cond:
            self._routing_mode = mode

    def control_mode(self) -> str:
        with self._cond:
            mode = self._controls.get("control_mode", "auto")
            return mode if mode in CONTROL_MODES else "auto"

    def set_control_mode(self, mode: str) -> str:
        if mode not in CONTROL_MODES:
            raise ValueError("control_mode must be one of {}".format(", ".join(CONTROL_MODES)))
        with self._cond:
            self._controls["control_mode"] = mode
            self._controls["camera_lock"] = mode == "yolo"
            self._snapshot = dict(self._snapshot, seq=self._snapshot["seq"] + 1)
            self._cond.notify_all()
            return mode

    def camera_lock(self) -> bool:
        with self._cond:
            return self._controls.get("control_mode") == "yolo" or bool(self._controls.get("camera_lock", False))

    def set_camera_lock(self, enabled: bool) -> bool:
        """Legacy Cam Lock toggle: ON selects YOLO mode, OFF returns to Auto Dual-Beam."""
        self.set_control_mode("yolo" if enabled else "auto")
        return bool(enabled)

    def publish(self, snapshot: dict) -> None:
        with self._cond:
            self._snapshot = dict(snapshot, seq=self._snapshot["seq"] + 1)
            self._cond.notify_all()

    def set_module(self, name: str, status: dict, notify: bool = False) -> None:
        """Update one module's status; `notify` pushes it to the dashboard now instead of with the next poll."""
        with self._cond:
            self._modules[name] = status
            if notify:
                self._snapshot = dict(self._snapshot, seq=self._snapshot["seq"] + 1)
                self._cond.notify_all()

    def module(self, name: str):
        with self._cond:
            status = self._modules.get(name)
            return None if status is None else dict(status)

    def latest(self) -> dict:
        with self._cond:
            snapshot = dict(self._snapshot)
            snapshot["modules"] = copy.deepcopy(self._modules)
            snapshot["controls"] = dict(self._controls)
        return snapshot

    def wait_newer(self, seq: int, timeout: float) -> dict:
        with self._cond:
            self._cond.wait_for(lambda: self._snapshot["seq"] != seq, timeout)
        return self.latest()


class DoaPoller:
    def __init__(self, device: dict, tracking: dict, state: SharedState):
        self.device = device
        self.source = tracking["source"]
        self.speech_only = tracking["speech_only"]
        self.track_drones = bool(tracking.get("track_drones", True))
        self.drone_cnn_prob = float(tracking.get("drone_cnn_prob", 0.30))
        self.drone_min_dbfs = float(tracking.get("drone_min_dbfs", -42.0))
        self.min_speech_energy = float(tracking.get("min_speech_energy", 0.0))
        self.smoothing = float(tracking.get("smoothing", 0.35))
        self.mute_during_servo_s = float(tracking.get("mute_during_servo_s", 0.5))
        confirm_s = float(tracking.get("confirm_s", 0.2))
        self.confirm_polls = max(1, round(confirm_s * device["poll_hz"])) if confirm_s > 0 else 1
        self.recent_raw: collections.deque[float | None] = collections.deque(maxlen=self.confirm_polls)
        self.servo_mute_until = -math.inf
        self.state = state
        self.period = 1.0 / device["poll_hz"]
        self.transport: Transport | None = None
        self.tracked = None
        self.tracked_at = None
        self.last_error = None
        self._applied_routing: str | None = None
        self._saved_routing: list[tuple[str, list[int]]] = []
        self._reset_link_state()

    def _reset_link_state(self):
        self.info = {}
        self.azimuths = (None,) * 4
        self.energy = (None,) * 4
        self.selected = (None, None)
        self.once_queue = list(INFO_ONCE)
        self.cycle = 0
        self.reads = 0
        self.rate_window_start = time.monotonic()
        self._applied_routing = None
        self._saved_routing = []

    def run(self, stop: threading.Event) -> None:
        try:
            while not stop.is_set():
                started = time.monotonic()
                try:
                    self.poll_once()
                except Exception as exc:
                    self._fail(exc)
                    stop.wait(1.0)
                    continue
                remaining = self.period - (time.monotonic() - started)
                if remaining > 0:
                    stop.wait(remaining)
        finally:
            self._close()

    def poll_once(self) -> None:
        if self.transport is None:
            self.transport = open_transport(self.device)
            self._reset_link_state()
            self.last_error = None
            log.info("Connected to the XVF3800 over %s", self.transport.name.upper())

        self._sync_mic_routing()
        doa = self.transport.read("DOA_VALUE")
        self.azimuths = self.transport.read("AEC_AZIMUTH_VALUES")
        try:
            self.energy = self.transport.read("AEC_SPENERGY_VALUES")
        except TransportError:
            pass
        if self.source == "processed":
            self.selected = self.transport.read("AUDIO_MGR_SELECTED_AZIMUTHS")
        self._read_extra()

        snapshot = self._snapshot(doa)
        self.state.publish(snapshot)
        self._log_rate(snapshot)

    def _read_extra(self) -> None:
        """One slower read per cycle so the direction keeps its full update rate."""
        self.cycle += 1
        if self.once_queue:
            self._store_info(*self.once_queue.pop(0))
            return
        if self.cycle % 2 == 0:
            name = FAST_EXTRAS[(self.cycle // 2) % len(FAST_EXTRAS)]
            try:
                value = self.transport.read(name)
            except TransportError:
                return
            if name == "AEC_SPENERGY_VALUES":
                self.energy = value
            else:
                self.selected = value
        else:
            self._store_info(*INFO_LIVE[(self.cycle // 2) % len(INFO_LIVE)])

    def _store_info(self, name, key, parse) -> None:
        try:
            self.info[key] = parse(self.transport.read(name))
        except TransportError:
            self.info[key] = None

    def _source_angle(self, doa_deg: int, source_override: str | None = None):
        src = source_override or self.source
        if src == "doa":
            return float(doa_deg)
        if src == "processed":
            return degrees(self.selected[0])
        if src == "free_beam":
            return degrees(self.azimuths[2])
        return degrees(self.azimuths[3])

    def _sync_mic_routing(self) -> None:
        """Route the 4 amplified linear mic channels over USB for the dedicated drone beamformer."""
        desired = self.state.routing_mode()
        if desired == self._applied_routing or self.transport is None:
            return
        if self._applied_routing is not None:
            self._restore_mic_routing()
        if desired is None:
            return
        try:
            if desired == "6ch":
                regs = ("AUDIO_MGR_OP_CH3", "AUDIO_MGR_OP_CH4", "AUDIO_MGR_OP_CH5", "AUDIO_MGR_OP_CH6")
                saved = [(reg, [int(x) for x in self.transport.read(reg)]) for reg in regs]
                for mic_idx, reg in enumerate(regs):
                    self.transport.write(reg, [3, mic_idx])
                self._saved_routing = saved
                self._applied_routing = "6ch"
                log.info("Routed XVF3800 CH3..CH6 -> amplified linear mics 0..3 for 4-mic drone beamformer")
            elif desired == "2ch_packed":
                saved = [
                    ("AUDIO_MGR_OP_PACKED", [int(x) for x in self.transport.read("AUDIO_MGR_OP_PACKED")]),
                    ("AUDIO_MGR_OP_ALL", [int(x) for x in self.transport.read("AUDIO_MGR_OP_ALL")]),
                    ("AUDIO_MGR_OP_UPSAMPLE", [int(x) for x in self.transport.read("AUDIO_MGR_OP_UPSAMPLE")]),
                ]
                self.transport.write("AUDIO_MGR_OP_UPSAMPLE", [0, 0])
                self.transport.write("AUDIO_MGR_OP_ALL", [3, 0, 3, 1, 3, 2, 3, 3, 0, 0, 0, 0])
                self.transport.write("AUDIO_MGR_OP_PACKED", [1, 1])
                self._saved_routing = saved
                self._applied_routing = "2ch_packed"
                log.info("Routed XVF3800 48k stereo -> packed 16k linear mics 0..3 for 4-mic drone beamformer")
        except Exception as exc:
            log.warning("Could not configure XVF3800 raw-mic routing (%s): %s", desired, exc)

    def _restore_mic_routing(self) -> None:
        if self.transport is not None and self._saved_routing:
            for reg, values in self._saved_routing:
                try:
                    self.transport.write(reg, values)
                except Exception:
                    pass
        self._saved_routing = []
        self._applied_routing = None

    def _drone_active(self) -> bool:
        """True when a drone is confirmed acoustically (CNN/BPF) or by sustained 4-mic coherent drone SNR.

        Camera detections and brief room bumps intentionally do NOT trigger drone mode, so when no
        drone is flying, all four human-VAD anti-jitter protections stay 100% active.
        """
        if not self.track_drones:
            return False
        drone_beam = self.state.module("drone_beam") or {}
        if drone_beam.get("ready") and drone_beam.get("sustained"):
            return True
        acoustic = self.state.module("acoustic") or {}
        if not acoustic.get("ready"):
            return False
        if acoustic.get("detected") or acoustic.get("cnn_detected") or acoustic.get("bpf_detected"):
            return True
        if self.drone_min_dbfs < 0.0:
            level = acoustic.get("level_dbfs")
            if level is not None and float(level) >= self.drone_min_dbfs:
                return True
        return False

    def _servo_muted(self, now_mono: float) -> bool:
        """Blank DoA updates while either pan or tilt motor is moving plus its ring-down tail."""
        if self.mute_during_servo_s <= 0.0:
            return False
        servo = self.state.module("servo") or {}
        tilt = self.state.module("tilt") or {}
        pan_moving = bool(servo.get("holding")) and servo.get("servo_type") == "continuous"
        if not pan_moving and servo.get("servo_type") == "positional" and servo.get("holding"):
            target = servo.get("target_deg")
            angle = servo.get("angle_deg")
            pan_moving = target is not None and angle is not None and abs(target - angle) > 0.2
        tilt_moving = bool(tilt.get("moving"))
        if pan_moving or tilt_moving:
            self.servo_mute_until = now_mono + self.mute_during_servo_s
            return True
        return now_mono < self.servo_mute_until

    def _snapshot(self, doa) -> dict:
        now = time.time()
        now_mono = time.monotonic()
        doa_deg = int(doa[0]) % 360
        speech = bool(int(doa[1]))
        servo_muted = self._servo_muted(now_mono)
        peak_energy = max((num(e) or 0.0) for e in self.energy)
        speech_active = speech and (self.min_speech_energy <= 0.0 or peak_energy >= self.min_speech_energy)
        drone_active = self._drone_active()

        drone_beam = self.state.module("drone_beam") or {}
        drone_beam_ready = bool(drone_beam.get("ready")) and drone_beam.get("azimuth_deg") is not None
        control_mode = self.state.control_mode()

        # Mode Selection (dashboard) chooses what drives pan + the displayed beam:
        #   auto          -> dual-beam arbitration (speech_focus <-> drone_4mic)
        #   respeaker_doa -> force XVF3800 Auto-select speech focus beam
        #   default_doa   -> force DOA_VALUE (LED-ring whole-degree heading)
        #   drone_4mic    -> force 4-mic Excess-SNR + Harmonic SRP-PHAT
        #   yolo          -> force YOLOv8 full pan + tilt camera lock
        # Quiet-room fallback is always speech_focus (never idle).
        loud_drone_overrides_speech = (
            bool(drone_beam.get("sustained")) and (drone_beam.get("snr_db") or 0.0) >= 18.0
        )
        use_drone_beam = (
            control_mode == "drone_4mic"
            or (control_mode == "auto" and drone_active and (not speech_active or loud_drone_overrides_speech))
        )
        use_speech_beam = control_mode in ("auto", "respeaker_doa") and not use_drone_beam

        if control_mode == "default_doa":
            # Default DOA intentionally skips servo-mute blanking so DOA_VALUE keeps
            # driving pan while the motors are moving.
            raw = self._source_angle(doa_deg, source_override="doa")
            raw_valid = raw is not None
            active_mode = "doa"
            active_beam = "default_doa"
        elif servo_muted:
            raw = self._source_angle(doa_deg)
            raw_valid = False
            active_mode = "servo_muted"
            active_beam = "servo_muted"
        elif control_mode == "yolo":
            active_mode = "yolo"
            tilt = self.state.module("tilt") or {}
            lock = tilt.get("lock") if tilt.get("mode") == "track" else None
            if lock and lock.get("azimuth_deg") is not None:
                raw = float(lock["azimuth_deg"])
                raw_valid = True
                active_beam = "yolo"
            else:
                raw = self._source_angle(doa_deg)
                raw_valid = False
                active_beam = "yolo_waiting"
        elif use_drone_beam:
            active_mode = "drone"
            if drone_beam_ready:
                raw = float(drone_beam["azimuth_deg"])
                raw_valid = (
                    control_mode == "drone_4mic"
                    or bool(drone_beam.get("confident"))
                    or float(drone_beam.get("confidence") or 0.0) >= 0.24
                )
                active_beam = "drone_4mic"
            elif drone_beam.get("enabled") is False:
                raw = self._source_angle(doa_deg, source_override="free_beam")
                raw_valid = raw is not None
                active_beam = "free_beam"
            else:
                raw = None
                raw_valid = False
                active_beam = "drone_4mic_waiting"
        else:
            # auto / respeaker_doa speech_focus, including quiet rooms (was idle).
            raw = self._source_angle(doa_deg)
            raw_valid = raw is not None and use_speech_beam
            active_mode = "speech" if speech_active else "continuous"
            active_beam = "speech_focus"

        self.recent_raw.append(raw if raw_valid else None)
        live = False
        if active_mode in ("drone", "yolo", "doa"):
            # Drone / YOLO / Default DOA: tolerate up to 1 outlier in the confirmation window.
            valid_angles = [float(a) for a in self.recent_raw if a is not None]
            needed_hits = max(1, self.confirm_polls - 1) if self.confirm_polls >= 4 else self.confirm_polls
            if active_mode == "yolo":
                needed_hits = 1
            if raw_valid and len(valid_angles) >= needed_hits:
                best_cluster: list[float] = []
                for anchor in valid_angles:
                    cluster = [b for b in valid_angles if abs(wrap180(b - anchor)) <= CONFIRM_SPREAD_DEG]
                    if len(cluster) > len(best_cluster):
                        best_cluster = cluster
                if len(best_cluster) >= needed_hits:
                    mean_deg = circular_mean_deg(best_cluster)
                    live = True
        elif raw_valid and len(self.recent_raw) == self.confirm_polls and all(a is not None for a in self.recent_raw):
            # Speech focus: all-polls-consistent confirmation.
            window = [float(a) for a in self.recent_raw if a is not None]
            mean_deg = circular_mean_deg(window)
            if max(abs(wrap180(a - mean_deg)) for a in window) <= 20.0:
                live = True

        if live:
            if (
                self.tracked is None
                or self.tracked_at is None
                or (now - self.tracked_at) > FRESH_ACQUIRE_GAP_S
                or abs(wrap180(mean_deg - self.tracked)) > SNAP_JUMP_DEG
            ):
                self.tracked = mean_deg
            else:
                self.tracked = (self.tracked + self.smoothing * wrap180(mean_deg - self.tracked)) % 360.0
            self.tracked_at = now

        beams = []
        for index, name in enumerate(BEAM_NAMES):
            beams.append({
                "name": name,
                "azimuth_deg": degrees(self.azimuths[index]),
                "energy": num(self.energy[index]),
            })
        if drone_beam.get("enabled") is not False:
            db_conf = float(drone_beam.get("confidence") or 0.0)
            beams.append({
                "name": "Drone 4-mic",
                "azimuth_deg": drone_beam.get("azimuth_deg") if drone_beam_ready else None,
                "energy": max(peak_energy, 2e5) * min(1.0, db_conf / 0.75) if drone_beam_ready else 0.0,
                "confidence": drone_beam.get("confidence"),
                "snr_db": drone_beam.get("snr_db"),
            })
        snapshot = {
            "t": now,
            "ok": True,
            "error": None,
            "transport": self.transport.name,
            "doa_deg": doa_deg,
            "speech": speech,
            "servo_muted": servo_muted,
            "control_mode": control_mode,
            "tracking_mode": active_mode,
            "active_beam": active_beam,
            "beams": beams,
            "selected_deg": [degrees(self.selected[0]), degrees(self.selected[1])],
            "tracking_source": self.source,
            "tracked_deg": self.tracked,
            "tracking_live": live,
            "tracked_age_s": None if self.tracked_at is None else now - self.tracked_at,
        }
        snapshot.update(self.info)
        return snapshot

    def _fail(self, exc: Exception) -> None:
        message = str(exc) or exc.__class__.__name__
        if message != self.last_error:
            log.warning("XVF3800 unavailable: %s", message)
            self.last_error = message
        self._close()
        self.state.publish({
            "t": time.time(),
            "ok": False,
            "error": message,
            "tracking_source": self.source,
            "tracked_deg": self.tracked,
            "tracking_live": False,
        })

    def _close(self) -> None:
        if self.transport is not None:
            self._restore_mic_routing()
            try:
                self.transport.close()
            except Exception:
                pass
            self.transport = None

    def _log_rate(self, snapshot: dict) -> None:
        self.reads += 1
        elapsed = time.monotonic() - self.rate_window_start
        if elapsed < 10.0:
            return
        tracked = snapshot["tracked_deg"]
        log.info("DOA %3d°  tracked %s  %s  %.1f Hz",
                 snapshot["doa_deg"],
                 "---" if tracked is None else "{:5.1f}°".format(tracked),
                 "speech" if snapshot["speech"] else "quiet",
                 self.reads / elapsed)
        self.reads = 0
        self.rate_window_start = time.monotonic()
