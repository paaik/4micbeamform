"""
Live CNN-guided drone azimuth estimation and frequency-masked beamforming
using the Seeed Studio reSpeaker XVF3800 4-Mic Array's raw 16 kHz channels.

Requires the 16 kHz, 6-channel USB firmware:
    xmos_firmwares/usb/respeaker_xvf3800_usb_dfu_firmware_v2.1.1_16k6ch.bin

USB capture layout (1-based):
  - Channels 1-2: XVF3800 processed stereo (ignored here)
  - Channels 3-6: Raw microphones 0-3 (indices 2..5 in 0-based numpy slicing)
"""

from __future__ import annotations

import argparse
import os
import queue
import subprocess
import sys
from typing import List, Optional, Tuple

import numpy as np
import sounddevice as sd
import torch

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(THIS_DIR)
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from scripts.Full_training_pipeline import DroneCNN
from scripts.drone_doa import (
    AZIMUTH_OFFSET_DEG,
    AmbientPowerTracker,
    CircularAzimuthTracker,
    DEFAULT_MIC_POSITIONS_M,
    DroneCNNMaskExtractor,
    MaskedSRPPHAT,
    RAW_SR,
    STFT_N_FFT,
    StreamingMaskedBeamformer,
    angular_distance_deg,
    stft_multichannel,
)

# =====================================================================
# DEFAULT CONFIGURATION (matches cnn/CNN_live.py)
# =====================================================================
WINDOW_SIZE_SEC = 1.0
HOP_SIZE_SEC = 0.25
CONF_THRESHOLD = 0.55

USB_TOTAL_CHANNELS = 6
RAW_MIC_SLICE = slice(2, 6)  # 1-based USB channels 3..6 -> 0-based indices 2..5
# Category 3 = individual microphones 0-3 with XVF3800 digital pre-amp (+39 dB,
# linear uniform gain + identical bulk delay across all 4 mics, zero beamforming
# or noise suppression). Category 1 unamplified raw sits at ~0.7 LSB in 16-bit
# USB PCM (-93 dBFS) where ADC quantization noise swamps acoustic phase.
DIRECT_MIC_CATEGORY = 3

FIRMWARE_16K6CH_REL = os.path.join(
    "xmos_firmwares", "usb", "respeaker_xvf3800_usb_dfu_firmware_v2.1.1_16k6ch.bin"
)
DEFAULT_MODEL_PATH = os.path.join(THIS_DIR, "drone_cnn_4class.pth")
DEFAULT_MEL_DIR = os.path.join(THIS_DIR, "audio_mels")
XVF_HOST_SCRIPT = os.path.join(REPO_ROOT, "python_control", "xvf_host.py")

INTERFERER_CONF_MIN = 0.20
INTERFERER_NULL_SEP_DEG = 25.0


# =====================================================================
# HARDWARE DISCOVERY & OPTIONAL RAW ROUTING
# =====================================================================
def configure_raw_channels_via_host(
    xvf_host_py: str = XVF_HOST_SCRIPT,
    category: int = DIRECT_MIC_CATEGORY,
) -> None:
    """
    Route individual microphones 0..3 (default category 3: pre-amplified linear
    mic signals before any beamforming/AEC/post-processing) onto USB channels 3..6
    using a single in-process USB session via python_control/xvf_host.py.
    Does NOT persist to flash.
    """
    py_ctrl_dir = os.path.dirname(xvf_host_py)
    if os.path.isdir(py_ctrl_dir) and py_ctrl_dir not in sys.path:
        sys.path.insert(0, py_ctrl_dir)

    commands = [
        ("AUDIO_MGR_OP_CH3", [category, 0]),
        ("AUDIO_MGR_OP_CH4", [category, 1]),
        ("AUDIO_MGR_OP_CH5", [category, 2]),
        ("AUDIO_MGR_OP_CH6", [category, 3]),
    ]
    print(f"Routing USB channels 3-6 to individual mics 0-3 (category {category}, volatile RAM)...")
    try:
        import xvf_host  # type: ignore

        dev = xvf_host.find()
        if dev is None:
            raise RuntimeError("No reSpeaker XVF3800 USB control device found (VID 0x2886, PID 0x001A).")
        try:
            for cmd, vals in commands:
                dev.write(cmd, vals)
                print(f"  {cmd} -> {vals}")
        finally:
            dev.close()
        return
    except ImportError:
        pass

    if not os.path.isfile(xvf_host_py):
        raise FileNotFoundError(f"Host control script missing: {xvf_host_py}")

    for cmd, vals in commands:
        full_cmd = [sys.executable, xvf_host_py, cmd, "--values", str(vals[0]), str(vals[1])]
        res = subprocess.run(full_cmd, capture_output=True, text=True)
        if res.returncode != 0:
            err_msg = (res.stderr or res.stdout).strip()
            raise RuntimeError(f"Failed running {' '.join(full_cmd)}: {err_msg}")
        print(f"  {cmd} -> {vals}")


def ensure_usable_mic_routing() -> None:
    """
    Automatically switch CH3-CH6 from unamplified Category 1 (~0.7 LSB in 16-bit
    USB PCM) to pre-amplified linear Category 3 if currently set to Category 1,
    so live runs work accurately even if the user forgets `--configure-raw`.
    """
    py_ctrl_dir = os.path.join(REPO_ROOT, "python_control")
    if os.path.isdir(py_ctrl_dir) and py_ctrl_dir not in sys.path:
        sys.path.insert(0, py_ctrl_dir)
    try:
        import xvf_host  # type: ignore

        dev = xvf_host.find()
        if dev is None:
            return
        try:
            ch_cmds = ("AUDIO_MGR_OP_CH3", "AUDIO_MGR_OP_CH4", "AUDIO_MGR_OP_CH5", "AUDIO_MGR_OP_CH6")
            current = [dev.read(c) for c in ch_cmds]
            expected = [(DIRECT_MIC_CATEGORY, i) for i in range(4)]
            if [tuple(x) if x else () for x in current] != expected:
                for i, c in enumerate(ch_cmds):
                    dev.write(c, [DIRECT_MIC_CATEGORY, i])
        finally:
            dev.close()
    except Exception:
        pass


def read_live_array_geometry() -> Optional[np.ndarray]:
    """
    Attempt to query `AEC_MIC_ARRAY_GEO` from a connected reSpeaker over USB so
    physical geometry automatically reflects firmware calibration if available.
    Falls back to None (using DEFAULT_MIC_POSITIONS_M) if pyusb/device unavailable.
    """
    py_ctrl_dir = os.path.join(REPO_ROOT, "python_control")
    if not os.path.isdir(py_ctrl_dir):
        return None
    if py_ctrl_dir not in sys.path:
        sys.path.insert(0, py_ctrl_dir)
    try:
        import xvf_host  # type: ignore

        dev = xvf_host.find()
        if dev is None:
            return None
        try:
            vals = dev.read("AEC_MIC_ARRAY_GEO")
        finally:
            dev.close()
        if vals and len(vals) == 12:
            arr = np.asarray(vals, dtype=np.float64).reshape(4, 3)
            if np.all(np.isfinite(arr)) and np.linalg.norm(arr) > 1e-3:
                return arr
    except Exception:
        return None
    return None


def _hostapi_priority(hostapi_name: str) -> int:
    """
    Rank PortAudio host APIs for 6-channel raw capture on Windows & cross-platform.
    Windows MME / DirectSound often fail to open 6-channel streams right after a
    firmware change (or report stale 2-ch/44.1 kHz formats), whereas WDM-KS and
    WASAPI talk directly to the kernel/USB endpoint at native 16 kHz 6-ch.
    """
    h = hostapi_name.upper()
    if "WDM-KS" in h:
        return 4
    if "WASAPI" in h:
        return 3
    if "ASIO" in h or "ALSA" in h or "CORE AUDIO" in h:
        return 3
    if "MME" in h:
        return 1
    if "DIRECTSOUND" in h:
        return 0
    return 2


def _probe_six_channel_stream(dev_idx: int, samplerate: int = RAW_SR) -> bool:
    """Return True if PortAudio can actually open a 6-channel 16 kHz InputStream on `dev_idx`."""
    try:
        sd.check_input_settings(
            device=dev_idx,
            channels=USB_TOTAL_CHANNELS,
            samplerate=samplerate,
            dtype="float32",
        )
        s = sd.InputStream(device=dev_idx, channels=USB_TOTAL_CHANNELS, samplerate=samplerate, dtype="float32")
        s.close()
        return True
    except Exception:
        return False


def find_respeaker_input_device(explicit_device: Optional[str | int]) -> Tuple[int, dict]:
    """
    Resolve the PortAudio input device index for the reSpeaker XVF3800 and verify
    that it exposes and can open 6 input channels at 16 kHz.
    """
    devices = sd.query_devices()
    hostapis = sd.query_hostapis()

    def _api_name(d: dict) -> str:
        idx = int(d.get("hostapi", 0))
        if 0 <= idx < len(hostapis):
            return str(hostapis[idx].get("name", ""))
        return ""

    if explicit_device is not None:
        try:
            dev_idx = int(explicit_device)
            info = dict(sd.query_devices(dev_idx))
            return dev_idx, info
        except ValueError:
            needle = str(explicit_device).lower()
            matches = [
                (i, dict(d))
                for i, d in enumerate(devices)
                if d.get("max_input_channels", 0) > 0 and needle in d.get("name", "").lower()
            ]
            if not matches:
                raise RuntimeError(
                    f"No audio input device matching '{explicit_device}'. "
                    "Run with --list-devices to inspect available inputs."
                )
            matches.sort(
                key=lambda pair: (
                    pair[1].get("max_input_channels", 0) >= USB_TOTAL_CHANNELS,
                    _hostapi_priority(_api_name(pair[1])),
                    abs(float(pair[1].get("default_samplerate", 0.0)) - RAW_SR) < 1.0,
                    pair[1].get("max_input_channels", 0),
                ),
                reverse=True,
            )
            for idx, info in matches:
                if info.get("max_input_channels", 0) >= USB_TOTAL_CHANNELS and _probe_six_channel_stream(idx):
                    return idx, info
            return matches[0]

    keywords = ("respeaker", "xvf3800", "xvf", "seeed")
    candidates = []
    for idx, d in enumerate(devices):
        max_in = int(d.get("max_input_channels", 0))
        if max_in <= 0:
            continue
        name_low = d.get("name", "").lower()
        if any(k in name_low for k in keywords):
            candidates.append((idx, dict(d)))

    if candidates:
        candidates.sort(
            key=lambda pair: (
                pair[1].get("max_input_channels", 0) >= USB_TOTAL_CHANNELS,
                _hostapi_priority(_api_name(pair[1])),
                abs(float(pair[1].get("default_samplerate", 0.0)) - RAW_SR) < 1.0,
                pair[1].get("max_input_channels", 0),
            ),
            reverse=True,
        )
        # Pick the first 6-channel endpoint that cleanly opens at 16 kHz
        for idx, info in candidates:
            if info.get("max_input_channels", 0) >= USB_TOTAL_CHANNELS and _probe_six_channel_stream(idx):
                return idx, info
        return candidates[0]

    raise RuntimeError(
        "Could not auto-detect a reSpeaker / XVF3800 USB audio input device.\n"
        "Connect the array or pass --device <index_or_name> (see --list-devices)."
    )


def verify_six_channel_support(dev_idx: int, dev_info: dict) -> None:
    max_ch = int(dev_info.get("max_input_channels", 0))
    if max_ch < USB_TOTAL_CHANNELS:
        fw_path = os.path.join(REPO_ROOT, FIRMWARE_16K6CH_REL)
        raise SystemExit(
            f"Selected device [{dev_idx}] '{dev_info.get('name')}' exposes only "
            f"{max_ch} input channel(s); 6 channels at 16 kHz are required to read "
            f"the four raw microphones on channels 3-6.\n"
            f"Flash the 16 kHz 6-channel USB image first:\n"
            f"  {fw_path}"
        )


def load_drone_cnn(model_path: str, data_mel_dir: str, device: str) -> Tuple[DroneCNN, List[str]]:
    checkpoint = torch.load(model_path, map_location=device)

    class_names: Optional[List[str]] = None
    if isinstance(checkpoint, dict) and "class_names" in checkpoint:
        class_names = list(checkpoint["class_names"])
    elif os.path.isdir(data_mel_dir):
        class_names = sorted(
            c for c in os.listdir(data_mel_dir)
            if os.path.isdir(os.path.join(data_mel_dir, c))
        )

    if not class_names:
        raise RuntimeError(
            f"Unable to determine class names from checkpoint '{model_path}' or '{data_mel_dir}'."
        )

    model = DroneCNN(len(class_names))
    state_dict = checkpoint["model_state_dict"] if isinstance(checkpoint, dict) and "model_state_dict" in checkpoint else checkpoint
    model.load_state_dict(state_dict)
    model.to(device)
    model.eval()
    return model, class_names


# =====================================================================
# LIVE CAPTURE, DOA & BEAMFORMING LOOP
# =====================================================================
def list_audio_devices() -> None:
    print(sd.query_devices())


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="CNN-guided drone azimuth & frequency-masked beamforming from raw ReSpeaker 4-mic audio"
    )
    parser.add_argument(
        "--device",
        default=None,
        help="Input audio device index or substring (auto-detects reSpeaker / XVF3800 by default)",
    )
    parser.add_argument(
        "--output-device",
        default=None,
        help="Optional output audio device index/name when --play is enabled",
    )
    parser.add_argument(
        "--list-devices",
        action="store_true",
        help="List available PortAudio devices and exit",
    )
    parser.add_argument(
        "--configure-raw",
        action="store_true",
        help="Run python_control/xvf_host.py once at startup to route raw mics 0-3 onto USB channels 3-6",
    )
    parser.add_argument(
        "--play",
        action="store_true",
        help="Monitor the frequency-masked mono drone beam on the audio output (use headphones to avoid feedback)",
    )
    parser.add_argument(
        "--conf-threshold",
        type=float,
        default=CONF_THRESHOLD,
        help=f"Minimum CNN drone confidence to update DOA (default: {CONF_THRESHOLD})",
    )
    parser.add_argument(
        "--azimuth-offset",
        type=float,
        default=AZIMUTH_OFFSET_DEG,
        help=f"Calibration rotation in degrees added to array coordinates (default: {AZIMUTH_OFFSET_DEG})",
    )
    parser.add_argument(
        "--model-path",
        default=DEFAULT_MODEL_PATH,
        help="Path to trained DroneCNN .pth checkpoint",
    )
    parser.add_argument(
        "--mel-dir",
        default=DEFAULT_MEL_DIR,
        help="Path to audio_mels directory for static Drone-vs-Noise mel prior",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    if args.list_devices:
        list_audio_devices()
        return

    if args.configure_raw:
        configure_raw_channels_via_host()
    else:
        ensure_usable_mic_routing()

    dev_idx, dev_info = find_respeaker_input_device(args.device)
    verify_six_channel_support(dev_idx, dev_info)

    mic_positions = read_live_array_geometry()
    if mic_positions is None:
        mic_positions = DEFAULT_MIC_POSITIONS_M

    device = "cuda" if torch.cuda.is_available() else "cpu"
    model, class_names = load_drone_cnn(args.model_path, args.mel_dir, device=device)

    extractor = DroneCNNMaskExtractor(
        model=model,
        class_names=class_names,
        data_mel_dir=args.mel_dir,
        drone_class_name="Drone",
        conf_threshold=args.conf_threshold,
        device=device,
    )
    srp = MaskedSRPPHAT(
        sr=RAW_SR,
        mic_positions=mic_positions,
        offset_deg=args.azimuth_offset,
    )
    tracker = CircularAzimuthTracker(alpha=0.65)
    ambient = AmbientPowerTracker(n_freq_bins=STFT_N_FFT // 2 + 1)

    window_samples = int(WINDOW_SIZE_SEC * RAW_SR)  # 16000
    hop_samples = int(HOP_SIZE_SEC * RAW_SR)        # 8000
    beamformer = StreamingMaskedBeamformer(window_samples=window_samples, hop_samples=hop_samples)

    in_queue: "queue.Queue[np.ndarray]" = queue.Queue()
    out_queue: "queue.Queue[np.ndarray]" = queue.Queue(maxsize=8)

    def in_callback(indata: np.ndarray, frames: int, time_info, status) -> None:
        if status:
            print(f"[audio-in] {status}", file=sys.stderr, flush=True)
        # Keep only raw mic channels 3-6 -> shape (frames, 4)
        in_queue.put(indata[:, RAW_MIC_SLICE].copy())

    def out_callback(outdata: np.ndarray, frames: int, time_info, status) -> None:
        if status:
            print(f"[audio-out] {status}", file=sys.stderr, flush=True)
        try:
            chunk = out_queue.get_nowait()
        except queue.Empty:
            outdata.fill(0.0)
            return
        if len(chunk) < frames:
            outdata[: len(chunk), 0] = chunk
            outdata[len(chunk) :, 0] = 0.0
        else:
            outdata[:, 0] = chunk[:frames]

    # Rolling 1.0 s 4-channel buffer: shape (window_samples, 4)
    sliding_mics = np.zeros((window_samples, 4), dtype=np.float32)
    samples_since_last_hop = 0

    print(f"Input device : [{dev_idx}] {dev_info.get('name')} ({RAW_SR} Hz, 6ch -> raw ch 3-6)")
    print(f"CNN classes  : {class_names} (target='{extractor.drone_class_name}', conf>={args.conf_threshold:.2f})")
    print(f"Monitor beam : {'ON (--play)' if args.play else 'OFF (print-only)'}")
    print("Listening... Press Ctrl+C to stop.\n")

    in_stream = sd.InputStream(
        device=dev_idx,
        channels=USB_TOTAL_CHANNELS,
        samplerate=RAW_SR,
        blocksize=hop_samples,
        dtype="float32",
        callback=in_callback,
    )

    out_dev = None
    if args.output_device is not None:
        try:
            out_dev = int(args.output_device)
        except ValueError:
            out_dev = args.output_device

    out_stream = (
        sd.OutputStream(
            device=out_dev,
            channels=1,
            samplerate=RAW_SR,
            blocksize=hop_samples,
            dtype="float32",
            callback=out_callback,
        )
        if args.play
        else None
    )

    try:
        with in_stream:
            if out_stream is not None:
                out_stream.start()
            while True:
                raw_chunk = in_queue.get()  # (chunk_len, 4)
                chunk_len = raw_chunk.shape[0]

                if chunk_len >= window_samples:
                    sliding_mics[:] = raw_chunk[-window_samples:]
                else:
                    sliding_mics = np.roll(sliding_mics, -chunk_len, axis=0)
                    sliding_mics[-chunk_len:, :] = raw_chunk

                samples_since_last_hop += chunk_len
                if samples_since_last_hop < hop_samples:
                    continue
                samples_since_last_hop = 0

                # 1. CNN classification + Grad-CAM / class-prior frequency masks on mic 0
                cnn_res = extractor.analyze_audio_16k(sliding_mics[:, 0])

                # 2. Four-channel STFT at 16 kHz
                X_stft = stft_multichannel(sliding_mics)

                # 3. Complementary pass for dominant non-drone interferer azimuth
                activity_w = ambient.spectral_activity_weight(X_stft)
                interf_srp = srp.estimate(X_stft, freq_mask_rfft=cnn_res.interferer_mask_rfft * activity_w)
                interf_az: Optional[float] = (
                    interf_srp.azimuth_deg if interf_srp.confidence >= INTERFERER_CONF_MIN else None
                )

                # 4. Drone azimuth update only when CNN detects Drone above threshold
                if cnn_res.is_drone:
                    active_drone_mask = cnn_res.spatial_mask_rfft * activity_w
                    drone_srp = srp.estimate(X_stft, freq_mask_rfft=active_drone_mask)
                    smoothed_az, is_stale = tracker.update(drone_srp.azimuth_deg, valid=True)
                    spatial_conf = drone_srp.confidence
                else:
                    if cnn_res.drone_prob < 0.35:
                        ambient.update_background(X_stft)
                    smoothed_az, is_stale = tracker.update(None, valid=False)
                    spatial_conf = 0.0

                # 5. Optional beamformed audio output (steered to active/held drone azimuth)
                if args.play:
                    if smoothed_az is not None and cnn_res.is_drone:
                        null_az = (
                            interf_az
                            if (
                                interf_az is not None
                                and angular_distance_deg(smoothed_az, interf_az) >= INTERFERER_NULL_SEP_DEG
                            )
                            else None
                        )
                        mono_hop = beamformer.process_window(
                            mics_window=sliding_mics,
                            target_azimuth_deg=smoothed_az,
                            freq_mask_rfft=cnn_res.beam_mask_rfft,
                            interferer_azimuth_deg=null_az,
                        )
                    else:
                        # Gate non-drone frames so loud room interferers are not played through
                        mono_hop = beamformer.process_window(
                            mics_window=sliding_mics,
                            target_azimuth_deg=smoothed_az if smoothed_az is not None else 0.0,
                            freq_mask_rfft=np.zeros_like(cnn_res.beam_mask_rfft),
                            interferer_azimuth_deg=None,
                        )
                    try:
                        out_queue.put_nowait(mono_hop)
                    except queue.Full:
                        pass

                # 6. Console telemetry each hop
                if smoothed_az is None:
                    drone_az_str = "N/A (acquiring)"
                elif is_stale:
                    drone_az_str = f"{smoothed_az:6.1f} deg [STALE]"
                else:
                    drone_az_str = f"{smoothed_az:6.1f} deg"

                interf_str = (
                    f"{interf_az:6.1f} deg (conf {interf_srp.confidence:.2f})"
                    if interf_az is not None
                    else f"none (peak {interf_srp.azimuth_deg:5.1f} deg, conf {interf_srp.confidence:.2f})"
                )

                print(
                    f"Class: {cnn_res.pred_label:<6} | "
                    f"Conf: {cnn_res.pred_conf:.2f} | "
                    f"Drone Az: {drone_az_str:<18} | "
                    f"Spatial Conf: {spatial_conf:.2f} | "
                    f"Interferer Az: {interf_str}",
                    flush=True,
                )

    except KeyboardInterrupt:
        print("\nStream stopped.")
    finally:
        if out_stream is not None:
            out_stream.stop()
            out_stream.close()
        extractor.close()


if __name__ == "__main__":
    main()
