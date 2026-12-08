"""Tracker settings: built-in defaults overlaid with an optional TOML file."""

from __future__ import annotations

import copy
import tomllib
from pathlib import Path

DEFAULT_PATH = Path(__file__).resolve().parent.parent / "doa_tracker.toml"

DEFAULTS = {
    "device": {
        "transport": "auto",
        "usb_vid": 0x2886,
        "usb_pid": 0x001A,
        "i2c_bus": 1,
        "i2c_address": 0x2C,
        "poll_hz": 20.0,
    },
    "tracking": {
        "source": "auto_beam",
        "control_mode": "auto",
        "speech_only": True,
        "track_drones": True,
        "drone_cnn_prob": 0.65,
        "drone_min_dbfs": 0.0,
        "min_speech_energy": 150000.0,
        "confirm_s": 0.2,
        "smoothing": 0.35,
        "mute_during_servo_s": 0.5,
    },
    "dashboard": {
        "enabled": True,
        "host": "0.0.0.0",
        "port": 8765,
        "open_browser": False,
    },
    "lcd": {
        "enabled": True,
        "refresh_hz": 8.0,
    },
    "servo": {
        "enabled": True,
        "gpio": 12,
        "backend": "auto",
        "servo_type": "continuous",
        "stop_pulse_us": 1500,
        "spin_offset_us": 130,
        "pos_turn_rate_dps": 115.0,
        "neg_turn_rate_dps": 240.0,
        "turn_rate_dps": 240.0,
        "cw_speed_ratio": 1.0,
        "seam_hysteresis_deg": 10.0,
        "min_pulse_us": 500,
        "max_pulse_us": 2400,
        "center_azimuth_deg": 0.0,
        "direction": 1,
        "out_of_range": "park",
        "camera_assist": False,
        "camera_forward_cm": 7.5,
        "camera_right_cm": 5.0,
        "sound_range_m": 10.0,
        "deadband_deg": 8.0,
        "camera_deadband_deg": 4.0,
        "min_move_deg": 6.0,
        "move_cooldown_s": 0.35,
        "max_speed_dps": 300.0,
        "release_after_s": 2.0,
    },
    "tilt": {
        "enabled": True,
        "gpio": 13,
        "backend": "auto",
        "servo_type": "positional",
        "stop_pulse_us": 1500,
        "spin_offset_us": 130,
        "turn_rate_dps": 240.0,
        "down_speed_ratio": 1.0,
        "start_elevation_deg": 0.0,
        "min_pulse_us": 550,
        "max_pulse_us": 2350,
        "level_servo_deg": 90.0,
        "direction": -1,
        "min_elevation_deg": 0.0,
        "max_elevation_deg": 90.0,
        "scan_elevations": [0.0, 45.0, 90.0],
        "scan_dwell_s": 2.0,
        "scan_speed_dps": 90.0,
        "max_speed_dps": 120.0,
        "deadband_deg": 2.0,
        "release_after_s": 0.3,
        "min_confidence": 0.45,
        "confirm_frames": 2,
        "lost_after_s": 2.0,
    },
    "camera": {
        "enabled": True,
        "width": 1280,
        "height": 960,
        "fps": 15,
        "jpeg_quality": 75,
        "hflip": True,
        "vflip": True,
        "hfov_deg": 62.2,
        "vfov_deg": 48.8,
        "max_box_area": 0.35,
        "max_box_dim": 0.65,
        "min_box_dim": 0.015,
        "max_aspect_ratio": 5.0,
    },
    "acoustic": {
        "enabled": True,
        "device": "auto",
        "sample_rate": 0,
        "fft_size": 8192,
        "hop_s": 0.1,
        "display_max_hz": 4000.0,
        "history_s": 30.0,
        "bpf_min_hz": 100.0,
        "bpf_max_hz": 800.0,
        "harmonics": 5,
        "min_harmonics": 3,
        "peak_db": 6.0,
        "tolerance_pct": 3.0,
        "confirm_s": 1.5,
        "hold_s": 2.0,
        "background_s": 60.0,
        "blades": 3,
        "spl_offset_db": 0.0,
        "cnn_enabled": True,
        "cnn_model": "cnn/drone_cnn_4class.pth",
        "cnn_window_s": 1.0,
        "cnn_hop_s": 0.5,
        "cnn_confidence": 0.65,
        "cnn_confirm_hops": 2,
    },
    "drone_beam": {
        "enabled": True,
        "device": "auto",
        "window_s": 0.35,
        "hop_s": 0.10,
        "min_freq_hz": 200.0,
        "max_freq_hz": 2600.0,
        "sound_speed_mps": 343.0,
        "min_confidence": 0.32,
        "trigger_snr_db": 12.0,
        "trigger_s": 0.6,
        "background_s": 30.0,
    },
    "cloud": {
        "enabled": False,
        "url": "",
        "table": "detections",
        "bucket": "photos",
        "key_env": "SUPABASE_KEY",
        "device_id": "drone-detector-1",
        "auto_rows": False,
        "sample_interval_s": 1.0,
        "upload_interval_s": 5.0,
        "max_queue": 5000,
    },
}

CHOICES = {
    ("device", "transport"): ("auto", "usb", "i2c"),
    ("tracking", "source"): ("auto_beam", "free_beam", "doa", "processed"),
    ("tracking", "control_mode"): ("auto", "respeaker_doa", "default_doa", "drone_4mic", "yolo"),
    ("tracking", "track_drones"): (True, False),
    ("servo", "backend"): ("auto", "hardware", "software"),
    ("servo", "servo_type"): ("continuous", "positional"),
    ("servo", "out_of_range"): ("park", "clamp", "mirror", "flip"),
    ("servo", "camera_assist"): (True, False),
    ("servo", "direction"): (1, -1),
    ("tilt", "backend"): ("auto", "hardware", "software"),
    ("tilt", "servo_type"): ("continuous", "positional"),
    ("tilt", "direction"): (1, -1),
    ("acoustic", "cnn_enabled"): (True, False),
    ("drone_beam", "enabled"): (True, False),
}


def load(path: Path | str | None = None) -> dict:
    settings = copy.deepcopy(DEFAULTS)
    if path is not None:
        with open(path, "rb") as handle:
            data = tomllib.load(handle)
        for section, values in data.items():
            if section not in settings or not isinstance(values, dict):
                raise ValueError("Unknown section [{}] in {}".format(section, path))
            for key, value in values.items():
                if key not in settings[section]:
                    raise ValueError("Unknown setting {}.{} in {}".format(section, key, path))
                settings[section][key] = value
        servo_raw = data.get("servo") if isinstance(data.get("servo"), dict) else {}
        if "turn_rate_dps" in servo_raw:
            base_rate = float(settings["servo"]["turn_rate_dps"])
            if "pos_turn_rate_dps" not in servo_raw:
                settings["servo"]["pos_turn_rate_dps"] = base_rate
            if "neg_turn_rate_dps" not in servo_raw:
                settings["servo"]["neg_turn_rate_dps"] = base_rate * float(settings["servo"].get("cw_speed_ratio", 1.0))
    validate(settings)
    return settings


def validate(settings: dict) -> None:
    for (section, key), allowed in CHOICES.items():
        if settings[section][key] not in allowed:
            raise ValueError("{}.{} must be one of {}".format(section, key, ", ".join(map(str, allowed))))
    if settings["device"]["poll_hz"] <= 0:
        raise ValueError("device.poll_hz must be positive")
    tracking = settings["tracking"]
    if tracking["min_speech_energy"] < 0:
        raise ValueError("tracking.min_speech_energy cannot be negative")
    if not 0.0 < tracking["drone_cnn_prob"] <= 1.0:
        raise ValueError("tracking.drone_cnn_prob must be in (0, 1]")
    if not -140.0 <= tracking["drone_min_dbfs"] <= 0.0:
        raise ValueError("tracking.drone_min_dbfs must be between -140 and 0 dBFS (0 disables level trigger)")
    if not 0.0 <= tracking["confirm_s"] <= 5.0:
        raise ValueError("tracking.confirm_s must be 0-5 seconds")
    if not 0.0 < tracking["smoothing"] <= 1.0:
        raise ValueError("tracking.smoothing must be in (0, 1]")
    if not 0.0 <= tracking["mute_during_servo_s"] <= 5.0:
        raise ValueError("tracking.mute_during_servo_s must be 0-5 seconds")
    if settings["lcd"]["refresh_hz"] <= 0:
        raise ValueError("lcd.refresh_hz must be positive")
    for section in ("servo", "tilt"):
        servo = settings[section]
        if not 0 < servo["min_pulse_us"] < servo["max_pulse_us"] < 20000:
            raise ValueError("{} pulse widths must satisfy 0 < min_pulse_us < max_pulse_us < 20000".format(section))
        if servo["max_speed_dps"] <= 0:
            raise ValueError("{}.max_speed_dps must be positive".format(section))
    pan = settings["servo"]
    for key in ("camera_forward_cm", "camera_right_cm"):
        value = pan[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not -100 <= value <= 100:
            raise ValueError("servo.{} must be a length from -100 to 100 cm".format(key))
    if isinstance(pan["sound_range_m"], bool) or not isinstance(pan["sound_range_m"], (int, float)) \
            or not 0 <= pan["sound_range_m"] <= 1000:
        raise ValueError("servo.sound_range_m must be 0 (source far away) or a distance up to 1000 m")
    if pan["servo_type"] == "continuous":
        if not 1000 <= pan["stop_pulse_us"] <= 2000:
            raise ValueError("servo.stop_pulse_us must be 1000-2000 us")
        if not 20 <= pan["spin_offset_us"] <= 500:
            raise ValueError("servo.spin_offset_us must be 20-500 us")
        if not 10.0 <= pan["turn_rate_dps"] <= 1000.0:
            raise ValueError("servo.turn_rate_dps must be 10-1000 degrees/second")
        if not 10.0 <= pan["pos_turn_rate_dps"] <= 1000.0:
            raise ValueError("servo.pos_turn_rate_dps must be 10-1000 degrees/second")
        if not 10.0 <= pan["neg_turn_rate_dps"] <= 1000.0:
            raise ValueError("servo.neg_turn_rate_dps must be 10-1000 degrees/second")
        if not 0.5 <= pan["cw_speed_ratio"] <= 2.0:
            raise ValueError("servo.cw_speed_ratio must be 0.5-2.0")
        if not 0.0 <= pan["seam_hysteresis_deg"] <= 45.0:
            raise ValueError("servo.seam_hysteresis_deg must be 0-45 degrees")
        if not 0.0 <= pan["min_move_deg"] <= 45.0:
            raise ValueError("servo.min_move_deg must be 0-45 degrees")
        if not 0.5 <= pan["camera_deadband_deg"] <= 45.0:
            raise ValueError("servo.camera_deadband_deg must be 0.5-45 degrees")
        if not 0.0 <= pan["move_cooldown_s"] <= 5.0:
            raise ValueError("servo.move_cooldown_s must be 0-5 seconds")

    tilt = settings["tilt"]
    if settings["servo"]["enabled"] and tilt["enabled"] and settings["servo"]["gpio"] == tilt["gpio"]:
        raise ValueError("servo.gpio and tilt.gpio must be different pins")
    low, high = tilt["min_elevation_deg"], tilt["max_elevation_deg"]
    if not (-90.0 <= low < high <= 90.0):
        raise ValueError("tilt elevations must satisfy -90 <= min_elevation_deg < max_elevation_deg <= 90")
    if not low <= tilt["start_elevation_deg"] <= high:
        raise ValueError("tilt.start_elevation_deg must be within min_elevation_deg..max_elevation_deg")
    if tilt["servo_type"] == "positional":
        for elevation in (low, high):
            servo_angle = tilt["level_servo_deg"] + tilt["direction"] * elevation
            if not 0 <= servo_angle <= 180:
                raise ValueError("tilt elevation {}° needs servo angle {}°, outside 0-180; check level_servo_deg "
                                 "and direction".format(elevation, servo_angle))
    else:
        if not 1000 <= tilt["stop_pulse_us"] <= 2000:
            raise ValueError("tilt.stop_pulse_us must be 1000-2000 us")
        if not 20 <= tilt["spin_offset_us"] <= 500:
            raise ValueError("tilt.spin_offset_us must be 20-500 us")
        if not 10.0 <= tilt["turn_rate_dps"] <= 1000.0:
            raise ValueError("tilt.turn_rate_dps must be 10-1000 degrees/second")
        if not 0.5 <= tilt["down_speed_ratio"] <= 2.0:
            raise ValueError("tilt.down_speed_ratio must be 0.5-2.0")
    scan = tilt["scan_elevations"]
    if not isinstance(scan, list) or not scan or not all(low <= float(e) <= high for e in scan):
        raise ValueError("tilt.scan_elevations must be a non-empty list within min/max_elevation_deg")
    if tilt["scan_speed_dps"] <= 0 or tilt["scan_dwell_s"] < 0 or tilt["lost_after_s"] <= 0 or tilt["release_after_s"] < 0:
        raise ValueError("tilt.scan_speed_dps and lost_after_s must be positive; scan_dwell_s and release_after_s not negative")
    if not isinstance(tilt["confirm_frames"], int) or tilt["confirm_frames"] < 1:
        raise ValueError("tilt.confirm_frames must be an integer >= 1")

    camera = settings["camera"]
    if not (64 <= camera["width"] <= 3280 and 64 <= camera["height"] <= 2464):
        raise ValueError("camera width/height must be within the IMX219's 3280x2464")
    if not 1 <= camera["fps"] <= 60 or not 10 <= camera["jpeg_quality"] <= 95:
        raise ValueError("camera.fps must be 1-60 and camera.jpeg_quality 10-95")
    if not (0 < camera["hfov_deg"] < 180 and 0 < camera["vfov_deg"] < 180):
        raise ValueError("camera field of view must be between 0 and 180 degrees")
    if not (0.01 <= camera["max_box_area"] <= 1.0 and 0.05 <= camera["max_box_dim"] <= 1.0):
        raise ValueError("camera.max_box_area must be 0.01-1.0 and max_box_dim 0.05-1.0")
    if not (0.0 <= camera["min_box_dim"] < camera["max_box_dim"] and camera["max_aspect_ratio"] >= 1.0):
        raise ValueError("camera.min_box_dim must be < max_box_dim and max_aspect_ratio >= 1.0")

    acoustic = settings["acoustic"]
    device = acoustic["device"]
    if isinstance(device, bool) or not isinstance(device, (int, str)) or device == "":
        raise ValueError('acoustic.device must be "auto", part of the input device name, or a device index')
    fft = acoustic["fft_size"]
    if not (isinstance(fft, int) and 1024 <= fft <= 65536 and fft & (fft - 1) == 0):
        raise ValueError("acoustic.fft_size must be a power of two from 1024 to 65536")
    if acoustic["sample_rate"] != 0 and not 8000 <= acoustic["sample_rate"] <= 192000:
        raise ValueError("acoustic.sample_rate must be 0 (the microphone's own rate) or 8000-192000")
    if not (0.02 <= acoustic["hop_s"] <= 1.0 and 5 <= acoustic["history_s"] <= 600):
        raise ValueError("acoustic.hop_s must be 0.02-1.0 and acoustic.history_s 5-600")
    if not 20 <= acoustic["bpf_min_hz"] < acoustic["bpf_max_hz"] <= 5000:
        raise ValueError("acoustic BPF search must satisfy 20 <= bpf_min_hz < bpf_max_hz <= 5000")
    if acoustic["display_max_hz"] < 500:
        raise ValueError("acoustic.display_max_hz must be at least 500")
    if not (2 <= acoustic["harmonics"] <= 12 and 1 <= acoustic["min_harmonics"] <= acoustic["harmonics"]):
        raise ValueError("acoustic needs 2 <= harmonics <= 12 and 1 <= min_harmonics <= harmonics")
    if acoustic["peak_db"] <= 0 or not 0.5 <= acoustic["tolerance_pct"] <= 10:
        raise ValueError("acoustic.peak_db must be positive and tolerance_pct 0.5-10")
    if acoustic["confirm_s"] <= 0 or acoustic["hold_s"] < 0 or acoustic["background_s"] < 0:
        raise ValueError("acoustic.confirm_s must be positive; hold_s and background_s not negative")
    if not (isinstance(acoustic["blades"], int) and acoustic["blades"] >= 1):
        raise ValueError("acoustic.blades must be a whole number of propeller blades")
    offset = acoustic["spl_offset_db"]
    if isinstance(offset, bool) or not isinstance(offset, (int, float)) or not 0 <= offset <= 200:
        raise ValueError("acoustic.spl_offset_db must be a number from 0 (off, show dBFS) to 200")
    if not isinstance(acoustic["cnn_model"], str) or not acoustic["cnn_model"].strip():
        raise ValueError("acoustic.cnn_model must be a non-empty path")
    if not (0.2 <= acoustic["cnn_window_s"] <= 10.0 and 0.05 <= acoustic["cnn_hop_s"] <= acoustic["cnn_window_s"]):
        raise ValueError("acoustic CNN needs 0.2 <= cnn_window_s <= 10 and 0.05 <= cnn_hop_s <= cnn_window_s")
    if not 0.0 < acoustic["cnn_confidence"] <= 1.0:
        raise ValueError("acoustic.cnn_confidence must be in (0, 1]")
    if not isinstance(acoustic["cnn_confirm_hops"], int) or acoustic["cnn_confirm_hops"] < 1:
        raise ValueError("acoustic.cnn_confirm_hops must be an integer >= 1")

    db = settings["drone_beam"]
    db_dev = db["device"]
    if isinstance(db_dev, bool) or not isinstance(db_dev, (int, str)) or db_dev == "":
        raise ValueError('drone_beam.device must be "auto", part of the device name, or a device index')
    if not (0.10 <= db["window_s"] <= 2.0 and 0.04 <= db["hop_s"] <= db["window_s"]):
        raise ValueError("drone_beam needs 0.10 <= window_s <= 2.0 and 0.04 <= hop_s <= window_s")
    if not 50.0 <= db["min_freq_hz"] < db["max_freq_hz"] <= 8000.0:
        raise ValueError("drone_beam needs 50 <= min_freq_hz < max_freq_hz <= 8000 Hz")
    if not 300.0 <= db["sound_speed_mps"] <= 380.0:
        raise ValueError("drone_beam.sound_speed_mps must be 300-380 m/s")
    if not 0.05 <= db["min_confidence"] <= 1.0:
        raise ValueError("drone_beam.min_confidence must be 0.05-1.0")
    if not 3.0 <= db["trigger_snr_db"] <= 60.0:
        raise ValueError("drone_beam.trigger_snr_db must be 3-60 dB")
    if not 0.1 <= db["trigger_s"] <= 10.0 or db["background_s"] < 0:
        raise ValueError("drone_beam.trigger_s must be 0.1-10 s and background_s >= 0")

    cloud = settings["cloud"]
    if cloud["enabled"] and not str(cloud["url"]).startswith("https://"):
        raise ValueError("cloud.url must be your Supabase project URL (https://...) when cloud.enabled = true")
    for key in ("table", "bucket", "key_env", "device_id"):
        if not isinstance(cloud[key], str) or not cloud[key].strip():
            raise ValueError("cloud.{} must be a non-empty name".format(key))
    if cloud["sample_interval_s"] <= 0 or cloud["upload_interval_s"] <= 0 or cloud["max_queue"] < 1:
        raise ValueError("cloud intervals must be positive and cloud.max_queue at least 1")
