"""Tilt the camera between 0 and 90 degrees of elevation to find and follow a drone.

Supports two tilt motor types (`[tilt] servo_type` in `doa_tracker.toml`):

- `"continuous"` (default): 360° continuous-rotation micro servo (e.g. SG90-360 / FS90R),
  where PWM pulse width controls angular velocity rather than position. Moves by pulsing
  `stop_pulse_us ± spin_offset_us` for the exact duration needed to turn `delta_deg` at
  `turn_rate_dps`, then immediately calls `driver.release()` (0 pulses) so the motor sits
  completely still during `scan_dwell_s` and while locked on target. Parks back at
  `start_elevation_deg` (0°) on clean shutdown.
- `"positional"`: standard 180° hobby servo where PWM pulse width maps directly to angle.

With nothing detected the tilt servo scans `scan_elevations` (default 0° -> 45° -> 90° ->
45° -> 0°), pausing `scan_dwell_s` at each stop so the camera captures sharp frames. When
the off-Pi detector reports a drone above `min_confidence`, it follows the drone's elevation
clamped to `[min_elevation_deg, max_elevation_deg]`.
"""

from __future__ import annotations

import csv
import logging
import math
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

from .servo import REOPEN_S, UPDATE_HZ, ServoError, open_driver, pulse_us, sweep

log = logging.getLogger(__name__)

TRACK_LOG = Path(__file__).resolve().parent.parent / "logs" / "drone_track.csv"
STOP_TOL_DEG = 0.25
SETTLE_DEG = 2.5
SPIN_POLL_S = 0.005


def best_detection(detections, min_confidence: float):
    """The highest-confidence box the tilt can follow, or None.

    Several boxes can be in one frame. Only one drone is tracked, and it is the
    one with the higher confidence, provided it clears min_confidence and has an elevation.
    """
    usable = [d for d in detections
              if d.get("confidence", 0.0) >= min_confidence and d.get("elevation_deg") is not None]
    if not usable:
        return None
    return max(usable, key=lambda d: d["confidence"])


def servo_angle(elevation: float, tilt: dict) -> float:
    return tilt["level_servo_deg"] + tilt["direction"] * elevation


def spin_pulse_us(moving_up: bool, tilt: dict) -> float:
    """PWM pulse width (us) to rotate a continuous-rotation tilt servo up or down."""
    sign = 1.0 if moving_up else -1.0
    return float(tilt["stop_pulse_us"]) + float(tilt["direction"]) * sign * float(tilt["spin_offset_us"])


def turn_rate_dps(moving_up: bool, tilt: dict) -> float:
    """Calibrated angular speed (deg/s) of the continuous-rotation servo."""
    base = float(tilt["turn_rate_dps"])
    return base if moving_up else base * float(tilt["down_speed_ratio"])


def max_spin_seconds(tilt: dict) -> float:
    """Hard safety cap so a single continuous move can never exceed the configured elevation span."""
    span = max(1.0, float(tilt["max_elevation_deg"]) - float(tilt["min_elevation_deg"]))
    slowest = max(10.0, min(turn_rate_dps(True, tilt), turn_rate_dps(False, tilt)))
    return span / slowest + 0.05


def sweep_elevations(tilt: dict) -> list[float]:
    low, high = float(tilt["min_elevation_deg"]), float(tilt["max_elevation_deg"])
    middle = round((low + high) / 2.0, 1)
    return [low, middle, high, middle, low]


def sweep_positions(tilt: dict) -> list[tuple[float, str]]:
    return [(servo_angle(e, tilt), "elevation {:4.1f}°".format(e)) for e in sweep_elevations(tilt)]


def move_continuous_blocking(driver, current_deg: float, goal_deg: float, tilt: dict) -> float:
    """Turn a continuous-rotation tilt servo from `current_deg` to `goal_deg` and release PWM."""
    low, high = float(tilt["min_elevation_deg"]), float(tilt["max_elevation_deg"])
    goal = max(low, min(high, goal_deg))
    delta = goal - current_deg
    if abs(delta) <= STOP_TOL_DEG:
        driver.release()
        return current_deg
    moving_up = delta > 0
    rate = turn_rate_dps(moving_up, tilt)
    duration = min(abs(delta) / rate, max_spin_seconds(tilt))
    pulse = spin_pulse_us(moving_up, tilt)
    t0 = time.monotonic()
    deadline = t0 + duration
    driver.pulse(pulse)
    try:
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            time.sleep(min(SPIN_POLL_S, rem))
    finally:
        driver.release()
    actual_dt = max(0.0, time.monotonic() - t0)
    sign = 1.0 if moving_up else -1.0
    return current_deg + sign * rate * actual_dt


def tilt_test(tilt: dict) -> int:
    """Sweep the tilt servo across min..max elevation (0° -> 45° -> 90° -> 45° -> 0°) and park back at start."""
    if tilt.get("servo_type") == "positional":
        return sweep(tilt, sweep_positions(tilt))

    driver = open_driver(tilt)
    elevation = float(tilt["start_elevation_deg"])
    stops = sweep_elevations(tilt)
    log.info(
        "Tilt servo on GPIO%d via %s (continuous mode: %.0f°-%.0f°, %.0f°/s at %d±%d us)",
        tilt["gpio"], driver.name, tilt["min_elevation_deg"], tilt["max_elevation_deg"],
        tilt["turn_rate_dps"], tilt["stop_pulse_us"], tilt["spin_offset_us"],
    )
    try:
        driver.release()
        log.info("elevation %5.1f°  pulse    0 us  start (camera level, motor stopped)", elevation)
        time.sleep(1.0)
        for goal in stops:
            delta = goal - elevation
            if abs(delta) > STOP_TOL_DEG:
                moving_up = delta > 0
                pulse = spin_pulse_us(moving_up, tilt)
                est_s = abs(delta) / turn_rate_dps(moving_up, tilt)
                log.info("moving %+5.1f° -> %5.1f°  pulse %4.0f us for %.2f s",
                         delta, goal, pulse, est_s)
                elevation = move_continuous_blocking(driver, elevation, goal, tilt)
            log.info("elevation %5.1f°  pulse    0 us  stopped (holding)", elevation)
            time.sleep(1.0)
    finally:
        try:
            start = float(tilt["start_elevation_deg"])
            if abs(elevation - start) > 1.0:
                log.info("Parking tilt back to %.1f°", start)
                move_continuous_blocking(driver, elevation, start, tilt)
            driver.release()
        except Exception:
            pass
        driver.close()
    return 0


class TiltController:
    def __init__(self, tilt: dict, state, hub=None, cloud=None):
        self.cfg = tilt
        self.state = state
        self.hub = hub
        self.cloud = cloud
        self.continuous = tilt.get("servo_type", "continuous") == "continuous"
        self.scan = sorted(float(e) for e in tilt["scan_elevations"])
        start = float(tilt.get("start_elevation_deg", self.scan[0]))
        self.elevation = start if self.continuous else self.scan[0]
        self.scan_index = min(range(len(self.scan)), key=lambda i: abs(self.scan[i] - self.elevation))
        self.scan_step = 1
        self.target = self.scan[self.scan_index]
        self.mode = "scan"
        self.arrived_at = None
        self.last_seq = None
        self.last_seen = -math.inf
        self.lock = None
        self.track_log = None
        self.last_logged = None
        self.driver = None
        self.last_attempt = -math.inf
        self.error = None
        self.spin_dir = 0
        self.spin_t = None
        self.spin_started_at = None
        self.holding = False
        self.settled_at = None
        self.confirm_streak = 0
        self.confirm_elev = None
        self.arrived_target = self.target if abs(self.elevation - self.target) <= SETTLE_DEG else None

    def run(self, stop: threading.Event) -> None:
        last = time.monotonic()
        try:
            while not stop.is_set():
                now = time.monotonic()
                if self.driver is None and now - self.last_attempt >= REOPEN_S:
                    self._open(now)
                wait_s = self._step(now, now - last)
                last = now
                self._report(now)
                stop.wait(wait_s)
        finally:
            self._close()

    def _open(self, now: float) -> None:
        self.last_attempt = now
        try:
            self.driver = open_driver(self.cfg)
        except (ServoError, OSError) as exc:
            if str(exc) != self.error:
                log.warning("Tilt servo unavailable: %s", exc)
            self.error = str(exc)
            return
        self.error = None
        self.spin_dir = 0
        self.spin_t = None
        self.spin_started_at = None
        if self.continuous:
            log.info(
                "Tilt servo on GPIO%d via %s (continuous %.0f°-%.0f°, %.0f°/s at %d±%d us)",
                self.cfg["gpio"], self.driver.name,
                self.cfg["min_elevation_deg"], self.cfg["max_elevation_deg"],
                self.cfg["turn_rate_dps"], self.cfg["stop_pulse_us"], self.cfg["spin_offset_us"],
            )
            try:
                self.driver.release()
            except OSError as exc:
                self._fail(exc)
        else:
            log.info("Tilt servo on GPIO%d via %s (positional %.0f°-%.0f°)",
                     self.cfg["gpio"], self.driver.name,
                     self.cfg["min_elevation_deg"], self.cfg["max_elevation_deg"])
            self._send_positional()

    def _step(self, now: float, elapsed: float) -> float:
        if self.continuous and self.driver is not None:
            self._integrate_spin(now)

        self._follow_detections(now)
        if self.mode == "track" and now - self.last_seen > self.cfg["lost_after_s"]:
            log.info("Drone lost at %.1f° elevation; scanning", self.elevation)
            self.mode, self.lock, self.last_logged = "scan", None, None
            self.scan_index = min(range(len(self.scan)), key=lambda i: abs(self.scan[i] - self.elevation))
            self.target, self.arrived_at, self.arrived_target = self.scan[self.scan_index], None, None
        if self.mode == "scan":
            self._advance_scan(now)

        if self.driver is None:
            return 1.0 / UPDATE_HZ
        if self.continuous:
            return self._step_continuous()
        self._step_positional(min(elapsed, 0.1), now)
        return 1.0 / UPDATE_HZ

    def _integrate_spin(self, now: float) -> None:
        if self.spin_dir == 0 or self.spin_t is None:
            return
        dt = max(0.0, min(now - self.spin_t, 0.25))
        self.spin_t = now
        rate = turn_rate_dps(self.spin_dir > 0, self.cfg)
        self.elevation += self.spin_dir * rate * dt

    def _stop_motor(self) -> None:
        if self.driver is None:
            self.spin_dir = 0
            self.spin_t = None
            self.spin_started_at = None
            return
        self._integrate_spin(time.monotonic())
        try:
            self.driver.release()
        except OSError as exc:
            self._fail(exc)
            return
        self.spin_dir = 0
        self.spin_t = None
        self.spin_started_at = None

    def _start_spin(self, want_dir: int) -> None:
        pulse = spin_pulse_us(want_dir > 0, self.cfg)
        try:
            self.driver.pulse(pulse)
        except OSError as exc:
            self._fail(exc)
            return
        t = time.monotonic()
        self.spin_dir = want_dir
        self.spin_t = t
        self.spin_started_at = t

    def _step_continuous(self) -> float:
        low, high = self.cfg["min_elevation_deg"], self.cfg["max_elevation_deg"]
        self.target = max(low, min(high, self.target))
        delta = self.target - self.elevation
        at_limit = (delta > 0 and self.elevation >= high - 1e-3) or (delta < 0 and self.elevation <= low + 1e-3)

        if self.spin_dir != 0:
            rate = turn_rate_dps(self.spin_dir > 0, self.cfg)
            timed_out = (
                self.spin_started_at is not None
                and (time.monotonic() - self.spin_started_at) >= max_spin_seconds(self.cfg)
            )
            crossed = delta * self.spin_dir <= 0
            # Normal target arrival (including minor OS wakeup overshoot): stop cleanly without reversing.
            overshoot_cap = max(SETTLE_DEG * 2.0, rate * 0.04)
            if abs(delta) <= STOP_TOL_DEG or (crossed and abs(delta) <= overshoot_cap) or at_limit or timed_out:
                self._stop_motor()
                self.arrived_target = self.target
                return 1.0 / UPDATE_HZ
            want_dir = 1 if delta > 0 else -1
            if want_dir != self.spin_dir:
                self._start_spin(want_dir)
                if self.driver is None:
                    return 1.0 / UPDATE_HZ
        else:
            if self.arrived_target == self.target or abs(delta) <= SETTLE_DEG or at_limit:
                self.arrived_target = self.target
                return 1.0 / UPDATE_HZ
            self._start_spin(1 if delta > 0 else -1)
            if self.driver is None:
                return 1.0 / UPDATE_HZ

        rate = turn_rate_dps(self.spin_dir > 0, self.cfg)
        rem_s = abs(self.target - self.elevation) / rate
        return max(0.001, min(SPIN_POLL_S, rem_s))

    def _step_positional(self, elapsed: float, now: float) -> None:
        delta = self.target - self.elevation
        if abs(delta) > 0.05:
            speed = self.cfg["max_speed_dps"] if self.mode == "track" else self.cfg["scan_speed_dps"]
            step = speed * elapsed
            self.elevation += max(-step, min(step, delta))
            self.settled_at = None
            self._send_positional()
        else:
            if self.settled_at is None:
                self.settled_at = now
            release_after = float(self.cfg.get("release_after_s", 0.3))
            if self.holding and release_after > 0.0 and (now - self.settled_at) >= release_after:
                try:
                    self.driver.release()
                    self.holding = False
                except OSError as exc:
                    self._fail(exc)

    def _follow_detections(self, now: float) -> None:
        result = None if self.hub is None else self.hub.latest_result()
        if result is None or result["seq"] == self.last_seq:
            return
        self.last_seq = result["seq"]
        detection = best_detection(result["detections"], self.cfg["min_confidence"])
        if detection is None:
            self.confirm_streak = 0
            self.confirm_elev = None
            return
        goal = max(self.cfg["min_elevation_deg"], min(self.cfg["max_elevation_deg"], detection["elevation_deg"]))
        if self.mode != "track":
            needed = max(1, int(self.cfg.get("confirm_frames", 2)))
            if self.confirm_elev is not None and abs(goal - self.confirm_elev) <= 12.0:
                self.confirm_streak += 1
            else:
                self.confirm_streak = 1
            self.confirm_elev = goal
            if self.confirm_streak < needed:
                return
        azimuth = detection.get("azimuth_deg")
        entering_track = self.mode != "track"
        if entering_track:
            log.info("Drone found (%s %.0f%%) at azimuth %s, elevation %.1f°; tracking",
                     detection["label"], detection["confidence"] * 100,
                     "unknown" if azimuth is None else "{:.1f}°".format(azimuth), goal)
            self.last_logged = (azimuth, goal)
        self.mode, self.lock, self.last_seen = "track", detection, now
        self._record(detection, result["seq"])
        ref = self.elevation if self.continuous else self.target
        if entering_track or abs(goal - ref) >= self.cfg["deadband_deg"]:
            self.target = goal
            self.arrived_target = None

    def _record(self, detection: dict, seq: int) -> None:
        """Append one track sample. Failures are logged once and then ignored."""
        azimuth = detection.get("azimuth_deg")
        previous = self.last_logged
        moved = previous is None or abs(detection["elevation_deg"] - previous[1]) >= 0.5 or (
            azimuth is not None and previous[0] is not None and abs((azimuth - previous[0] + 180) % 360 - 180) >= 0.5)
        if moved:
            log.info("Drone track: azimuth %s  elevation %.1f°  %s %.0f%%",
                     "—" if azimuth is None else "{:6.1f}°".format(azimuth),
                     detection["elevation_deg"], detection["label"], detection["confidence"] * 100)
            self.last_logged = (azimuth, detection["elevation_deg"])
        if self.cloud is not None:
            self.cloud.submit(detection.get("label") or "unknown", azimuth, detection.get("elevation_deg"),
                              confidence=detection.get("confidence"), frame=seq)
        try:
            if self.track_log is None:
                TRACK_LOG.parent.mkdir(parents=True, exist_ok=True)
                new = not TRACK_LOG.exists() or TRACK_LOG.stat().st_size == 0
                self.track_log = TRACK_LOG.open("a", newline="", encoding="utf-8")
                self._writer = csv.writer(self.track_log)
                if new:
                    self._writer.writerow(("time", "frame", "azimuth_deg", "elevation_deg", "confidence", "label"))
            self._writer.writerow((
                datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                seq,
                "" if azimuth is None else "{:.2f}".format(azimuth),
                "{:.2f}".format(detection["elevation_deg"]),
                "{:.3f}".format(detection["confidence"]),
                detection["label"],
            ))
            self.track_log.flush()
        except OSError as exc:
            log.warning("Could not write %s: %s", TRACK_LOG, exc)
            self._close_log()

    def _close_log(self) -> None:
        if self.track_log is not None:
            try:
                self.track_log.close()
            except OSError:
                pass
            self.track_log = None

    def _advance_scan(self, now: float) -> None:
        if self.continuous:
            if self.spin_dir != 0 or (self.arrived_target != self.target and abs(self.elevation - self.target) > SETTLE_DEG) or len(self.scan) < 2:
                return
        elif abs(self.elevation - self.target) > 0.05 or len(self.scan) < 2:
            return
        if self.arrived_at is None:
            self.arrived_at = now
        if now - self.arrived_at < self.cfg["scan_dwell_s"]:
            return
        if not 0 <= self.scan_index + self.scan_step < len(self.scan):
            self.scan_step = -self.scan_step
        self.scan_index += self.scan_step
        self.target, self.arrived_at, self.arrived_target = self.scan[self.scan_index], None, None

    def _send_positional(self) -> None:
        try:
            self.driver.pulse(pulse_us(servo_angle(self.elevation, self.cfg), self.cfg))
            self.holding = True
        except OSError as exc:
            self._fail(exc)

    def _fail(self, exc: Exception) -> None:
        log.warning("Tilt servo output failed: %s", exc)
        self.error = str(exc)
        self.spin_dir = 0
        self.spin_t = None
        self.spin_started_at = None
        self.holding = False
        self.settled_at = None
        if self.driver is not None:
            try:
                self.driver.close()
            except Exception:
                pass
            self.driver = None

    def _close(self) -> None:
        if self.driver is not None:
            try:
                if self.continuous:
                    self._integrate_spin(time.monotonic())
                    self.driver.release()
                    start = float(self.cfg.get("start_elevation_deg", 0.0))
                    if abs(self.elevation - start) > 1.0:
                        log.info("Parking tilt servo from %.1f° back to %.1f°", self.elevation, start)
                        self.elevation = move_continuous_blocking(self.driver, self.elevation, start, self.cfg)
                    self.driver.release()
            except Exception:
                pass
            try:
                self.driver.close()
            except Exception:
                pass
            self.driver = None
            self.spin_dir = 0
            self.spin_t = None
            self.spin_started_at = None
        self._close_log()

    def _report(self, now: float) -> None:
        moving = (self.spin_dir != 0) if self.continuous else (abs(self.target - self.elevation) > 0.05)
        if self.hub is not None:
            self.hub.pose = {"elevation_deg": self.elevation if self.driver else None, "moving": moving}
        self.state.set_module("tilt", {
            "enabled": True,
            "gpio": self.cfg["gpio"],
            "backend": None if self.driver is None else self.driver.name,
            "servo_type": "continuous" if self.continuous else "positional",
            "mode": self.mode,
            "elevation_deg": round(self.elevation, 1),
            "target_deg": round(self.target, 1),
            "servo_deg": None if self.continuous else round(servo_angle(self.elevation, self.cfg), 1),
            "moving": moving,
            "lock": self.lock,
            "last_seen_s": None if self.lock is None else round(now - self.last_seen, 2),
            "error": self.error,
        })
