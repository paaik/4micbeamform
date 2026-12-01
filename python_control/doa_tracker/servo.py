"""Drive the pan servo toward the tracked azimuth (or locked camera drone).

Supports two pan motor types (`[servo] servo_type` in `doa_tracker.toml`):

- `"continuous"` (default): 360° continuous-rotation SG90, giving full 360° compass
  coverage while protecting the camera ribbon cable. Tracks an unwrapped shaft angle
  relative to `center_azimuth_deg` (0°):
    * CCW branch:  0° -> +90° -> +180°  (azimuths 0° -> 90° -> 180°)
    * CW branch:   0° -> -90° -> -180°  (azimuths 0° -> 270° -> 180°)
  Crossing 0° (e.g. 350° <-> 10°) moves smoothly across 0° (-10° <-> +10°). Crossing
  past 180° beyond `seam_hysteresis_deg` unwinds back through 0° so the shaft never
  exceeds ~half a turn in either direction and never tangles the cable. Parks back at
  0° on clean shutdown.
- `"positional"`: standard 180° SG90 covering `center_azimuth_deg ± 90°` with `out_of_range`
  handling ("park", "clamp", "mirror", "flip").

Hardware PWM comes from the Raspberry Pi 5 RP1 PWM0 block through sysfs, which
needs `dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4` in /boot/firmware/config.txt.
lgpio's software-timed pulses are the fallback.
"""

from __future__ import annotations

import glob
import logging
import math
import os
import shutil
import threading
import time
from pathlib import Path

log = logging.getLogger(__name__)

RP1_PWM0 = "1f00098000.pwm"
HW_PWM_CHANNELS = {12: 0, 13: 1, 18: 2, 19: 3}
PERIOD_NS = 20_000_000
SYSFS_PWM = Path("/sys/class/pwm")
CHANNEL_FILES = ("period", "duty_cycle", "enable", "polarity")
UPDATE_HZ = 50.0
REOPEN_S = 5.0
EDGE_HYSTERESIS_DEG = 10.0
PAN_STOP_TOL_DEG = 0.3
PAN_SPIN_POLL_S = 0.005


class ServoError(Exception):
    pass


def wrap180(degrees: float) -> float:
    return (degrees + 180.0) % 360.0 - 180.0


def camera_look_azimuth(azimuth: float, servo: dict) -> float:
    """Heading the camera must use to look at a sound the array hears at `azimuth`.

    The camera is camera_forward_cm along the array's 0° axis and camera_right_cm
    toward 270° (right, looking along 0°). The sound is taken to be sound_range_m
    out from the array centre; 0 treats it as far enough that the offset doesn't matter.
    """
    range_m = float(servo.get("sound_range_m") or 0.0)
    if range_m <= 0.0:
        return azimuth
    theta = math.radians(azimuth)
    camera_x = servo["camera_forward_cm"] / 100.0
    camera_y = -servo["camera_right_cm"] / 100.0
    dx = range_m * math.cos(theta) - camera_x
    dy = range_m * math.sin(theta) - camera_y
    if dx * dx + dy * dy < 1e-8:
        return azimuth
    return math.degrees(math.atan2(dy, dx)) % 360.0


def aim(azimuth: float, servo: dict, end: str = "front") -> tuple[float, str]:
    """Servo angle (0-180, 90 = centre) for a positional pan servo, and horn state."""
    relative = wrap180(azimuth - servo["center_azimuth_deg"])
    mode = servo["out_of_range"]
    limit = 90.0 + EDGE_HYSTERESIS_DEG
    if mode == "flip":
        rear = end == "rear"
        if abs(wrap180(relative - 180.0) if rear else relative) > limit:
            rear = not rear
        end = "rear" if rear else "front"
        if rear:
            relative = wrap180(relative - 180.0)
        relative = max(-90.0, min(90.0, relative))
    elif mode == "park":
        if end == "parked" and abs(relative) > 90.0 or abs(relative) > limit:
            end, relative = "parked", 0.0
        else:
            end, relative = "front", max(-90.0, min(90.0, relative))
    else:
        end = "front"
        if abs(relative) > 90.0:
            if mode == "mirror":
                relative = math.copysign(180.0, relative) - relative
            else:
                relative = math.copysign(90.0, relative)
    return 90.0 + servo["direction"] * relative, end


def pointing_azimuth(angle: float, servo: dict, rear: bool = False) -> float:
    return (servo["center_azimuth_deg"] + (angle - 90.0) * servo["direction"] + (180.0 if rear else 0.0)) % 360.0


def pulse_us(angle: float, servo: dict) -> float:
    span = servo["max_pulse_us"] - servo["min_pulse_us"]
    return servo["min_pulse_us"] + span * max(0.0, min(180.0, angle)) / 180.0


def pan_twist_limit_deg(servo: dict) -> float:
    """Maximum shaft twist from 0° in either direction (180° + seam hysteresis)."""
    return 180.0 + float(servo.get("seam_hysteresis_deg", 10.0))


def unwrap_pan_shaft(azimuth: float, current_shaft: float, servo: dict) -> float:
    """Map compass `azimuth` (0-360°) to a cable-safe shaft angle in [-limit, +limit].

    * +shaft turns CCW: 0° -> +90° (az 90°) -> +180° (az 180°).
    * -shaft turns CW:  0° -> -90° (az 270°) -> -180° (az 180°).
    * Crossing 0° (350° <-> 10°) moves directly across 0° (-10° <-> +10°).
    * Crossing past 180° beyond `seam_hysteresis_deg` unwinds back through 0° so the
      camera cable never twists past ~half a turn or loops multiple revolutions.
    """
    rel = wrap180(azimuth - servo["center_azimuth_deg"])
    limit = pan_twist_limit_deg(servo)
    ordered = (rel + 360.0, rel, rel - 360.0) if current_shaft >= 0.0 else (rel - 360.0, rel, rel + 360.0)
    candidates = [c for c in ordered if -limit <= c <= limit]
    if not candidates:
        return max(-180.0, min(180.0, rel))
    return min(candidates, key=lambda c: abs(c - current_shaft))


def shaft_to_azimuth(shaft_deg: float, servo: dict) -> float:
    return (servo["center_azimuth_deg"] + shaft_deg) % 360.0


def pan_spin_pulse_us(turning_ccw: bool, servo: dict) -> float:
    """PWM pulse width (us) to rotate a continuous-rotation pan servo CCW (+) or CW (-)."""
    sign = 1.0 if turning_ccw else -1.0
    return float(servo["stop_pulse_us"]) + float(servo["direction"]) * sign * float(servo["spin_offset_us"])


def pan_turn_rate_dps(turning_pos: bool, servo: dict) -> float:
    """Calibrated angular speed (deg/s) for +shaft (0->90->180) vs -shaft (360->270->180)."""
    if turning_pos:
        return float(servo.get("pos_turn_rate_dps") or servo["turn_rate_dps"])
    return float(
        servo.get("neg_turn_rate_dps")
        or (float(servo["turn_rate_dps"]) * float(servo.get("cw_speed_ratio", 1.0)))
    )


def max_pan_spin_seconds(servo: dict) -> float:
    span = 2.0 * pan_twist_limit_deg(servo)
    slowest = max(10.0, min(pan_turn_rate_dps(True, servo), pan_turn_rate_dps(False, servo)))
    return span / slowest + 0.1


def move_pan_continuous_blocking(driver, current_shaft: float, goal_shaft: float, servo: dict) -> float:
    """Turn a continuous-rotation pan servo from `current_shaft` to `goal_shaft` and release PWM."""
    limit = pan_twist_limit_deg(servo)
    goal = max(-limit, min(limit, goal_shaft))
    delta = goal - current_shaft
    if abs(delta) <= PAN_STOP_TOL_DEG:
        driver.release()
        return current_shaft
    turning_ccw = delta > 0
    rate = pan_turn_rate_dps(turning_ccw, servo)
    duration = min(abs(delta) / rate, max_pan_spin_seconds(servo))
    pulse = pan_spin_pulse_us(turning_ccw, servo)
    t0 = time.monotonic()
    deadline = t0 + duration
    driver.pulse(pulse)
    try:
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            time.sleep(min(PAN_SPIN_POLL_S, rem))
    finally:
        driver.release()
    actual_dt = max(0.0, time.monotonic() - t0)
    sign = 1.0 if turning_ccw else -1.0
    return current_shaft + sign * rate * actual_dt


def find_pwm_chip() -> Path | None:
    for chip in sorted(SYSFS_PWM.glob("pwmchip*")):
        if RP1_PWM0 in os.path.realpath(chip / "device"):
            return chip
    return None


def export_channel(chip: Path, channel: int, timeout: float = 2.0) -> Path:
    path = chip / "pwm{}".format(channel)
    if not path.exists():
        (chip / "export").write_text(str(channel))
    deadline = time.monotonic() + timeout
    while not os.access(path / "duty_cycle", os.W_OK):
        if time.monotonic() > deadline:
            raise ServoError("{} is not writable by this user".format(path))
        time.sleep(0.05)
    return path


class HardwarePwm:
    name = "hardware PWM"

    def __init__(self, gpio: int):
        if gpio not in HW_PWM_CHANNELS:
            raise ServoError("GPIO{} has no RP1 hardware PWM channel (use 12, 13, 18 or 19)".format(gpio))
        chip = find_pwm_chip()
        if chip is None:
            raise ServoError("RP1 PWM0 is not enabled; add dtoverlay=pwm,pin={},func=4 to "
                             "/boot/firmware/config.txt and reboot".format(gpio))
        try:
            self.path = export_channel(chip, HW_PWM_CHANNELS[gpio])
            self._write("duty_cycle", 0)
            self._write("period", PERIOD_NS)
            self._write("enable", 1)
        except PermissionError as exc:
            raise ServoError("No permission for {} ({}); run --prepare-hardware as root first".format(chip, exc)) from exc

    def _write(self, name: str, value: int) -> None:
        (self.path / name).write_text(str(value))

    def pulse(self, microseconds: float) -> None:
        self._write("duty_cycle", int(microseconds * 1000))

    def release(self) -> None:
        self._write("duty_cycle", 0)

    def close(self) -> None:
        self._write("duty_cycle", 0)
        self._write("enable", 0)


def open_header_gpiochip(lgpio):
    """Pi 5 exposes the 40-pin header as pinctrl-rp1; its gpiochip number depends on the kernel."""
    for device in sorted(glob.glob("/dev/gpiochip*")):
        handle = lgpio.gpiochip_open(int(device[len("/dev/gpiochip"):]))
        label = lgpio.gpio_get_chip_info(handle)[3]
        if label.startswith("pinctrl-rp1") or label.startswith("pinctrl-bcm"):
            return handle
        lgpio.gpiochip_close(handle)
    raise ServoError("No Raspberry Pi header GPIO chip found")


class SoftwarePwm:
    name = "lgpio software PWM"

    def __init__(self, gpio: int):
        try:
            import lgpio
        except ImportError as exc:
            raise ServoError("lgpio is not installed (sudo apt install python3-lgpio)") from exc
        self._lgpio = lgpio
        self._gpio = gpio
        self._handle = open_header_gpiochip(lgpio)
        try:
            lgpio.gpio_claim_output(self._handle, gpio, 0)
        except lgpio.error as exc:
            lgpio.gpiochip_close(self._handle)
            raise ServoError("Cannot claim GPIO{} ({})".format(gpio, exc)) from exc

    def pulse(self, microseconds: float) -> None:
        self._lgpio.tx_servo(self._handle, self._gpio, int(microseconds), 50)

    def release(self) -> None:
        self._lgpio.tx_servo(self._handle, self._gpio, 0)

    def close(self) -> None:
        self.release()
        self._lgpio.gpio_free(self._handle, self._gpio)
        self._lgpio.gpiochip_close(self._handle)


def open_driver(servo: dict):
    backend = servo["backend"]
    if backend in ("auto", "hardware"):
        try:
            return HardwarePwm(servo["gpio"])
        except (ServoError, OSError) as exc:
            if backend == "hardware":
                raise
            log.warning("Hardware PWM unavailable (%s); falling back to lgpio software pulses", exc)
    return SoftwarePwm(servo["gpio"])


def prepare_hardware(servos: list[dict], group: str) -> int:
    """Run as root before the service starts: export each servo's PWM channel and hand it to `group`."""
    for servo in servos:
        if not servo["enabled"] or servo["backend"] == "software":
            continue
        channel = HW_PWM_CHANNELS.get(servo["gpio"])
        chip = find_pwm_chip()
        if channel is None or chip is None:
            log.warning("Hardware PWM is not available for GPIO%d; it will use software pulses", servo["gpio"])
            continue
        try:
            path = export_channel(chip, channel)
            for name in CHANNEL_FILES:
                target = path / name
                if target.exists():
                    shutil.chown(target, group=group)
                    os.chmod(target, 0o664)
            log.info("Exported %s for group %s", path, group)
        except (OSError, LookupError, ServoError) as exc:
            log.warning("Could not prepare hardware PWM for GPIO%d: %s", servo["gpio"], exc)
    return 0


# Azimuths for the pan test: CCW 0 -> +90 -> +180 -> +90 -> 0, then CW 0 -> -90 (270) -> -180 (180) -> -90 -> 0.
PAN_TEST_PATH = (0.0, 90.0, 180.0, 90.0, 0.0, -90.0, -180.0)
PAN_CONTINUOUS_TEST_SHAFTS = (90.0, 180.0, 90.0, 0.0, -90.0, -180.0, -90.0, 0.0)
PAN_TEST_DPS = 30.0
PAN_TEST_PAUSE_S = 1.0


END_CHANGES = {
    "front": "tracking with the front end of the horn",
    "rear": "swapping to the rear end of the horn",
    "parked": "out of range; parking at the centre",
}


def pan_test(servo: dict) -> int:
    """Test the pan servo across CCW 0->90->180->0 and CW 0->270->180->0."""
    driver = open_driver(servo)
    if servo.get("servo_type", "continuous") == "continuous":
        shaft = 0.0
        log.info(
            "Pan servo on GPIO%d via %s (continuous ±180° mode: +shaft %.0f°/s, -shaft %.0f°/s at %d±%d us)",
            servo["gpio"], driver.name,
            pan_turn_rate_dps(True, servo), pan_turn_rate_dps(False, servo),
            servo["stop_pulse_us"], servo["spin_offset_us"],
        )
        try:
            driver.release()
            log.info("shaft %+6.1f°  azimuth %5.1f°  pulse    0 us  start (facing %.0f°, stopped)",
                     shaft, shaft_to_azimuth(shaft, servo), servo["center_azimuth_deg"])
            time.sleep(PAN_TEST_PAUSE_S)
            for goal in PAN_CONTINUOUS_TEST_SHAFTS:
                delta = goal - shaft
                if abs(delta) > PAN_STOP_TOL_DEG:
                    ccw = delta > 0
                    pulse = pan_spin_pulse_us(ccw, servo)
                    est_s = abs(delta) / pan_turn_rate_dps(ccw, servo)
                    log.info("turning %s %+6.1f° -> shaft %+6.1f° (azimuth %5.1f°)  pulse %4.0f us for %.2f s (%.0f°/s)",
                             "+shaft (pos_turn_rate_dps)" if ccw else "-shaft (neg_turn_rate_dps)", delta, goal,
                             shaft_to_azimuth(goal, servo), pulse, est_s, pan_turn_rate_dps(ccw, servo))
                    shaft = move_pan_continuous_blocking(driver, shaft, goal, servo)
                log.info("shaft %+6.1f°  azimuth %5.1f°  pulse    0 us  stopped",
                         shaft, shaft_to_azimuth(shaft, servo))
                time.sleep(PAN_TEST_PAUSE_S)
        finally:
            try:
                if abs(shaft) > 1.0:
                    log.info("Unwinding pan servo from %+.1f° back to 0.0°", shaft)
                    move_pan_continuous_blocking(driver, shaft, 0.0, servo)
                driver.release()
            except Exception:
                pass
            driver.close()
        return 0

    log.info("Servo on GPIO%d via %s; turning at %.0f°/s, out_of_range = %s",
             servo["gpio"], driver.name, PAN_TEST_DPS, servo["out_of_range"])
    step = PAN_TEST_DPS / UPDATE_HZ
    max_turn = servo["max_speed_dps"] / UPDATE_HZ
    azimuth, end = PAN_TEST_PATH[0], "front"
    angle = aim(azimuth, servo)[0]
    try:
        for goal in PAN_TEST_PATH:
            while True:
                azimuth = goal if abs(goal - azimuth) <= step else azimuth + math.copysign(step, goal - azimuth)
                target, changed = aim(azimuth % 360.0, servo, end)
                if changed != end:
                    log.info("  azimuth %5.1f°: %s", azimuth % 360.0, END_CHANGES[changed])
                end = changed
                angle += max(-max_turn, min(max_turn, target - angle))
                driver.pulse(pulse_us(angle, servo))
                if azimuth == goal and abs(target - angle) < 1e-6:
                    break
                time.sleep(1.0 / UPDATE_HZ)
            log.info("azimuth %5.1f°  servo %5.1f°  pulse %4.0f us  %s points at %5.1f°",
                     goal % 360.0, angle, pulse_us(angle, servo),
                     "parked, front end" if end == "parked" else end + " end",
                     pointing_azimuth(angle, servo, end == "rear"))
            time.sleep(PAN_TEST_PAUSE_S)
    finally:
        driver.close()
    return 0


def sweep(servo: dict, positions: list[tuple[float, str]]) -> int:
    """Move through (servo angle, description) pairs at 20°/s, so a tilt test cannot slam into the stop."""
    driver = open_driver(servo)
    speed = 20.0
    log.info("Servo on GPIO%d via %s, moving at %.0f°/s", servo["gpio"], driver.name, speed)
    angle = float(servo.get("level_servo_deg", positions[0][0]))
    try:
        driver.pulse(pulse_us(angle, servo))
        log.info("servo %5.1f°  pulse %4.0f us  start (level pose)", angle, pulse_us(angle, servo))
        time.sleep(1.0)
        for goal, description in positions:
            while abs(goal - angle) > 0.05:
                step = math.copysign(min(speed / UPDATE_HZ, abs(goal - angle)), goal - angle)
                angle += step
                driver.pulse(pulse_us(angle, servo))
                time.sleep(1.0 / UPDATE_HZ)
            angle = goal
            log.info("servo %5.1f°  pulse %4.0f us  %s", angle, pulse_us(angle, servo), description)
            time.sleep(1.0)
    finally:
        driver.close()
    return 0


class ServoController:
    def __init__(self, servo: dict, state):
        self.cfg = servo
        self.state = state
        self.continuous = servo.get("servo_type", "continuous") == "continuous"
        self.driver = None
        self.angle = 90.0
        self.target = 90.0
        self.shaft_deg = 0.0
        self.target_shaft = 0.0
        self.arrived_target = 0.0
        self.spin_dir = 0
        self.spin_t = None
        self.spin_started_at = None
        self.end = "front"
        self.source = "sound"
        self.holding = False
        self.last_move = 0.0
        self.last_stop_t = -math.inf
        self.last_stop_wall_t = 0.0
        self.last_attempt = -math.inf
        self.error = None

    def run(self, stop: threading.Event) -> None:
        last = time.monotonic()
        try:
            while not stop.is_set():
                now = time.monotonic()
                if self.driver is None and now - self.last_attempt >= REOPEN_S:
                    self._open(now)
                wait_s = self._step(now, now - last)
                last = now
                self._report()
                stop.wait(wait_s)
        finally:
            self._close()

    def _open(self, now: float) -> None:
        self.last_attempt = now
        try:
            self.driver = open_driver(self.cfg)
        except (ServoError, OSError) as exc:
            if str(exc) != self.error:
                log.warning("Servo unavailable: %s", exc)
            self.error = str(exc)
            return
        self.error = None
        self.spin_dir = 0
        self.spin_t = None
        self.spin_started_at = None
        if self.cfg["camera_forward_cm"] or self.cfg["camera_right_cm"]:
            log.info("Camera is %.1f cm forward and %.1f cm toward 270° of the array centre; "
                     "sound bearings are aimed for a source %.1f m away",
                     self.cfg["camera_forward_cm"], self.cfg["camera_right_cm"], self.cfg["sound_range_m"])
        if self.continuous:
            log.info(
                "Pan servo on GPIO%d via %s (continuous ±180° around %.0f°: +shaft %.0f°/s, -shaft %.0f°/s at %d±%d us)",
                self.cfg["gpio"], self.driver.name, self.cfg["center_azimuth_deg"],
                pan_turn_rate_dps(True, self.cfg), pan_turn_rate_dps(False, self.cfg),
                self.cfg["stop_pulse_us"], self.cfg["spin_offset_us"],
            )
            try:
                self.driver.release()
                self.holding = False
            except OSError as exc:
                self._lost(exc)
        else:
            log.info("Servo on GPIO%d via %s", self.cfg["gpio"], self.driver.name)
            self._send_positional()

    def _camera_lock_enabled(self) -> bool:
        if hasattr(self.state, "camera_lock"):
            return bool(self.state.camera_lock())
        return bool(self.cfg["camera_assist"])

    def _goal_target(self):
        """Return (azimuth_deg, source, lock_detection)."""
        if self._camera_lock_enabled():
            tilt = self.state.module("tilt") or {}
            lock = tilt.get("lock") if tilt.get("mode") == "track" else None
            if lock is None and not tilt.get("enabled", True):
                vision = self.state.module("vision") or {}
                if vision.get("detector_online") and (vision.get("age_s") or 0.0) <= 2.0:
                    dets = [d for d in (vision.get("detections") or [])
                            if d.get("confidence", 0.0) >= 0.4 and d.get("azimuth_deg") is not None]
                    if dets:
                        lock = max(dets, key=lambda d: d["confidence"])
            if lock and lock.get("azimuth_deg") is not None:
                return lock["azimuth_deg"], "camera", lock
        tracked = self.state.latest().get("tracked_deg")
        if tracked is None:
            return None, "sound", None
        return camera_look_azimuth(tracked, self.cfg), "sound", None

    def _goal_azimuth(self):
        azimuth, source, _lock = self._goal_target()
        return azimuth, source

    def _step(self, now: float, elapsed: float) -> float:
        if self.continuous and self.driver is not None:
            self._integrate_spin(now)

        azimuth, source, lock = self._goal_target()
        entering_camera = source == "camera" and self.source != "camera"
        if source != self.source:
            log.info("Pan servo now following the %s", "drone in the camera image" if source == "camera" else "sound")
            self.source = source

        if self.continuous:
            if azimuth is not None and self.spin_dir == 0:
                if source == "camera":
                    cam_deadband = float(self.cfg.get("camera_deadband_deg", 4.0))
                    min_step = max(3.0, cam_deadband)
                    frame_t = None if lock is None else lock.get("frame_t")
                    fresh_frame = (
                        entering_camera
                        or frame_t is None
                        or frame_t >= self.last_stop_wall_t
                        or (time.time() - self.last_stop_wall_t) > 0.6
                    )
                    if fresh_frame and (now - self.last_stop_t) >= 0.18:
                        goal = unwrap_pan_shaft(azimuth, self.shaft_deg, self.cfg)
                        if abs(goal - self.shaft_deg) >= min_step:
                            self.target_shaft = goal
                            self.arrived_target = None
                else:
                    cooldown = float(self.cfg.get("move_cooldown_s", 0.35))
                    min_step = max(float(self.cfg["deadband_deg"]), float(self.cfg.get("min_move_deg", 6.0)))
                    if (now - self.last_stop_t) >= cooldown:
                        goal = unwrap_pan_shaft(azimuth, self.shaft_deg, self.cfg)
                        if abs(goal - self.shaft_deg) >= min_step:
                            self.target_shaft = goal
                            self.arrived_target = None
            if self.driver is None:
                return 1.0 / UPDATE_HZ
            return self._step_continuous()

        if azimuth is not None:
            goal, end = aim(azimuth, self.cfg, self.end)
            deadband = float(self.cfg.get("camera_deadband_deg", 4.0)) if source == "camera" else float(self.cfg["deadband_deg"])
            if end != self.end or abs(goal - self.target) >= deadband:
                self.target, self.end = goal, end
        if self.driver is None:
            return 1.0 / UPDATE_HZ
        delta = self.target - self.angle
        if abs(delta) > 0.05:
            step = self.cfg["max_speed_dps"] * min(elapsed, 0.1)
            self.angle += max(-step, min(step, delta))
            self._send_positional()
        elif (self.holding and self.cfg["release_after_s"] > 0
              and time.monotonic() - self.last_move > self.cfg["release_after_s"]):
            try:
                self.driver.release()
                self.holding = False
            except OSError as exc:
                self._lost(exc)
        return 1.0 / UPDATE_HZ

    def _integrate_spin(self, now: float) -> None:
        if self.spin_dir == 0 or self.spin_t is None:
            return
        dt = max(0.0, min(now - self.spin_t, 0.25))
        self.spin_t = now
        rate = pan_turn_rate_dps(self.spin_dir > 0, self.cfg)
        self.shaft_deg += self.spin_dir * rate * dt

    def _stop_motor(self) -> None:
        if self.driver is None:
            self.spin_dir = 0
            self.spin_t = None
            self.spin_started_at = None
            self.holding = False
            return
        self._integrate_spin(time.monotonic())
        try:
            self.driver.release()
        except OSError as exc:
            self._lost(exc)
            return
        self.spin_dir = 0
        self.spin_t = None
        self.spin_started_at = None
        self.holding = False
        self.last_stop_t = time.monotonic()
        self.last_stop_wall_t = time.time()

    def _start_spin(self, want_dir: int) -> None:
        pulse = pan_spin_pulse_us(want_dir > 0, self.cfg)
        try:
            self.driver.pulse(pulse)
        except OSError as exc:
            self._lost(exc)
            return
        t = time.monotonic()
        self.spin_dir = want_dir
        self.spin_t = t
        self.spin_started_at = t
        self.holding = True
        self.last_move = t

    def _step_continuous(self) -> float:
        limit = pan_twist_limit_deg(self.cfg)
        self.target_shaft = max(-limit, min(limit, self.target_shaft))
        delta = self.target_shaft - self.shaft_deg
        active_deadband = (
            float(self.cfg.get("camera_deadband_deg", 4.0))
            if self.source == "camera"
            else float(self.cfg["deadband_deg"])
        )
        settle = max(2.5, active_deadband)
        at_limit = (delta > 0 and self.shaft_deg >= limit - 1e-3) or (delta < 0 and self.shaft_deg <= -limit + 1e-3)

        if self.spin_dir != 0:
            rate = pan_turn_rate_dps(self.spin_dir > 0, self.cfg)
            timed_out = (
                self.spin_started_at is not None
                and (time.monotonic() - self.spin_started_at) >= max_pan_spin_seconds(self.cfg)
            )
            crossed = delta * self.spin_dir <= 0
            overshoot_cap = max(settle * 2.0, rate * 0.04)
            if abs(delta) <= PAN_STOP_TOL_DEG or (crossed and abs(delta) <= overshoot_cap) or at_limit or timed_out:
                self._stop_motor()
                self.arrived_target = self.target_shaft
                return 1.0 / UPDATE_HZ
            want_dir = 1 if delta > 0 else -1
            if want_dir != self.spin_dir:
                self._start_spin(want_dir)
                if self.driver is None:
                    return 1.0 / UPDATE_HZ
        else:
            if self.arrived_target == self.target_shaft or abs(delta) <= settle or at_limit:
                self.arrived_target = self.target_shaft
                return 1.0 / UPDATE_HZ
            self._start_spin(1 if delta > 0 else -1)
            if self.driver is None:
                return 1.0 / UPDATE_HZ

        rate = pan_turn_rate_dps(self.spin_dir > 0, self.cfg)
        rem_s = abs(self.target_shaft - self.shaft_deg) / rate
        return max(0.001, min(PAN_SPIN_POLL_S, rem_s))

    def _send_positional(self) -> None:
        try:
            self.driver.pulse(pulse_us(self.angle, self.cfg))
        except OSError as exc:
            self._lost(exc)
            return
        self.holding = True
        self.last_move = time.monotonic()

    def _lost(self, exc: Exception) -> None:
        log.warning("Servo output failed: %s", exc)
        self.error = str(exc)
        self.spin_dir = 0
        self.spin_t = None
        self.spin_started_at = None
        if self.driver is not None:
            try:
                self.driver.close()
            except Exception:
                pass
            self.driver = None
            self.holding = False

    def _close(self) -> None:
        if self.driver is not None:
            try:
                if self.continuous:
                    self._integrate_spin(time.monotonic())
                    self.driver.release()
                    if abs(self.shaft_deg) > 1.0:
                        log.info("Unwinding pan servo from %+.1f° back to 0.0°", self.shaft_deg)
                        self.shaft_deg = move_pan_continuous_blocking(self.driver, self.shaft_deg, 0.0, self.cfg)
                    self.driver.release()
            except Exception:
                pass
            try:
                self.driver.close()
            except Exception:
                pass
            self.driver = None
            self.holding = False
            self.spin_dir = 0
            self.spin_t = None
            self.spin_started_at = None

    def _report(self) -> None:
        cam_lock = self._camera_lock_enabled()
        if self.continuous:
            self.state.set_module("servo", {
                "enabled": True,
                "gpio": self.cfg["gpio"],
                "backend": None if self.driver is None else self.driver.name,
                "servo_type": "continuous",
                "angle_deg": round(self.shaft_deg, 1),
                "target_deg": round(self.target_shaft, 1),
                "pointing_deg": round(shaft_to_azimuth(self.shaft_deg, self.cfg), 1),
                "end": "front",
                "source": self.source,
                "camera_lock": cam_lock,
                "holding": self.spin_dir != 0,
                "error": self.error,
            })
            return
        self.state.set_module("servo", {
            "enabled": True,
            "gpio": self.cfg["gpio"],
            "backend": None if self.driver is None else self.driver.name,
            "servo_type": "positional",
            "angle_deg": round(self.angle, 1),
            "target_deg": round(self.target, 1),
            "pointing_deg": round(pointing_azimuth(self.angle, self.cfg, self.end == "rear"), 1),
            "end": self.end,
            "source": self.source,
            "camera_lock": cam_lock,
            "holding": self.holding,
            "error": self.error,
        })
