"""
Real-time Azimuth Tracker Dashboard for CNN-guided Drone Beamforming.

Opens a dark-themed Tkinter GUI (zero extra dependencies) showing:
  - 360 deg polar compass matching doc/doa.jpg (0 deg = USB bottom, 90 deg = Left,
    180 deg = Top/Opposite USB, 270 deg = Right, clockwise)
  - Live SRP-PHAT spatial spectrum lobe + smoothed Drone Azimuth vector + Interferer marker
  - CNN detection status, confidence bar, spatial confidence bar, and rolling azimuth history
  - Built-in `--demo` mode to preview and test the dashboard without hardware connected

Usage:
  # Live with ReSpeaker 4-mic array:
  python cnn/azimuth_dashboard.py --configure-raw

  # Simulated moving drone + louder interferer (no hardware needed):
  python cnn/azimuth_dashboard.py --demo
"""

from __future__ import annotations

import argparse
import math
import os
import queue
import sys
import threading
import time
import tkinter as tk
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional

import numpy as np
import sounddevice as sd
import torch

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from live_beamform import (
    CONF_THRESHOLD,
    DEFAULT_MEL_DIR,
    DEFAULT_MODEL_PATH,
    HOP_SIZE_SEC,
    INTERFERER_CONF_MIN,
    INTERFERER_NULL_SEP_DEG,
    RAW_MIC_SLICE,
    USB_TOTAL_CHANNELS,
    WINDOW_SIZE_SEC,
    configure_raw_channels_via_host,
    ensure_usable_mic_routing,
    find_respeaker_input_device,
    list_audio_devices,
    load_drone_cnn,
    read_live_array_geometry,
    verify_six_channel_support,
)
from scripts.drone_doa import (
    AZIMUTH_OFFSET_DEG,
    AmbientPowerTracker,
    CircularAzimuthTracker,
    DEFAULT_MIC_POSITIONS_M,
    DroneCNNMaskExtractor,
    MaskedSRPPHAT,
    RAW_SR,
    SPATIAL_MAX_FREQ_HZ,
    SPATIAL_MIN_FREQ_HZ,
    STFT_N_FFT,
    StreamingMaskedBeamformer,
    angular_distance_deg,
    compute_mic_delays,
    stft_multichannel,
)


# =====================================================================
# TELEMETRY PACKET SHARED BETWEEN AUDIO WORKER & UI
# =====================================================================
@dataclass
class TrackerFrame:
    timestamp: float
    pred_label: str
    pred_conf: float
    drone_prob: float
    is_drone: bool
    drone_az_deg: Optional[float]
    raw_drone_az_deg: Optional[float]
    is_stale: bool
    spatial_conf: float
    interferer_az_deg: Optional[float]
    interferer_conf: float
    srp_grid_deg: np.ndarray
    srp_spectrum: np.ndarray       # normalized [0, 1] for polar lobe plot
    freq_mask_64: np.ndarray       # 64-mel combined mask in [0, 1]


def _normalize_spectrum(spec: np.ndarray) -> np.ndarray:
    s = np.asarray(spec, dtype=np.float32)
    lo, hi = float(s.min()), float(s.max())
    if hi - lo < 1e-7:
        return np.zeros_like(s)
    return (s - lo) / (hi - lo)


# =====================================================================
# BACKGROUND WORKERS (LIVE HARDWARE & SYNTHETIC DEMO)
# =====================================================================
def run_live_worker(
    args: argparse.Namespace,
    frame_queue: "queue.Queue[TrackerFrame]",
    stop_event: threading.Event,
) -> None:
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

    window_samples = int(WINDOW_SIZE_SEC * RAW_SR)
    hop_samples = int(HOP_SIZE_SEC * RAW_SR)
    beamformer = StreamingMaskedBeamformer(window_samples=window_samples, hop_samples=hop_samples)

    in_queue: "queue.Queue[np.ndarray]" = queue.Queue()
    out_queue: "queue.Queue[np.ndarray]" = queue.Queue(maxsize=8)

    def in_callback(indata: np.ndarray, frames: int, time_info, status) -> None:
        in_queue.put(indata[:, RAW_MIC_SLICE].copy())

    def out_callback(outdata: np.ndarray, frames: int, time_info, status) -> None:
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

    sliding_mics = np.zeros((window_samples, 4), dtype=np.float32)
    samples_since_last_hop = 0
    last_srp_norm = np.zeros_like(srp.grid_deg, dtype=np.float32)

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
            while not stop_event.is_set():
                try:
                    raw_chunk = in_queue.get(timeout=0.2)
                except queue.Empty:
                    continue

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

                cnn_res = extractor.analyze_audio_16k(sliding_mics[:, 0])
                X_stft = stft_multichannel(sliding_mics)

                activity_w = ambient.spectral_activity_weight(X_stft)
                interf_srp = srp.estimate(X_stft, freq_mask_rfft=cnn_res.interferer_mask_rfft * activity_w)
                interf_az = (
                    interf_srp.azimuth_deg if interf_srp.confidence >= INTERFERER_CONF_MIN else None
                )

                if cnn_res.is_drone:
                    active_drone_mask = cnn_res.spatial_mask_rfft * activity_w
                    drone_srp = srp.estimate(X_stft, freq_mask_rfft=active_drone_mask)
                    smoothed_az, is_stale = tracker.update(drone_srp.azimuth_deg, valid=True)
                    raw_az = drone_srp.azimuth_deg
                    spatial_conf = drone_srp.confidence
                    last_srp_norm = _normalize_spectrum(drone_srp.spectrum)
                else:
                    if cnn_res.drone_prob < 0.35:
                        ambient.update_background(X_stft)
                    smoothed_az, is_stale = tracker.update(None, valid=False)
                    raw_az = None
                    spatial_conf = 0.0
                    last_srp_norm = last_srp_norm * 0.65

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

                pkt = TrackerFrame(
                    timestamp=time.time(),
                    pred_label=cnn_res.pred_label,
                    pred_conf=cnn_res.pred_conf,
                    drone_prob=cnn_res.drone_prob,
                    is_drone=cnn_res.is_drone,
                    drone_az_deg=smoothed_az,
                    raw_drone_az_deg=raw_az,
                    is_stale=is_stale,
                    spatial_conf=spatial_conf,
                    interferer_az_deg=interf_az,
                    interferer_conf=interf_srp.confidence,
                    srp_grid_deg=srp.grid_deg,
                    srp_spectrum=last_srp_norm.copy(),
                    freq_mask_64=cnn_res.combined_mel_64.copy(),
                )
                _push_latest(frame_queue, pkt)
    finally:
        if out_stream is not None:
            out_stream.stop()
            out_stream.close()
        extractor.close()


def run_demo_worker(
    args: argparse.Namespace,
    frame_queue: "queue.Queue[TrackerFrame]",
    stop_event: threading.Event,
) -> None:
    """
    Synthesizes a live 4-channel acoustic room every 0.35 s:
      - A quieter harmonic drone orbiting smoothly around the array (with brief
        dropouts so STALE hold behavior is visible)
      - A +15 dB louder stationary/slowly-drifting interferer at another angle
    Runs the real `MaskedSRPPHAT` + `CircularAzimuthTracker` on the synthesized
    4-channel audio.
    """
    rng = np.random.default_rng(7)
    sr = RAW_SR
    n_samples = sr  # 1.0 s window
    t_vec = np.arange(n_samples, dtype=np.float64) / sr
    rfft_freqs = np.fft.rfftfreq(STFT_N_FFT, d=1.0 / sr)
    srp = MaskedSRPPHAT(sr=sr, offset_deg=args.azimuth_offset)
    tracker = CircularAzimuthTracker(alpha=0.45)

    drone_harmonics_hz = [180.0, 360.0, 540.0, 720.0, 900.0]
    drone_mask = np.zeros_like(rfft_freqs, dtype=np.float32)
    for f0 in drone_harmonics_hz:
        drone_mask += np.exp(-0.5 * ((rfft_freqs - f0) / 18.0) ** 2).astype(np.float32)
    drone_mask[rfft_freqs > SPATIAL_MAX_FREQ_HZ] = 0.0
    drone_mask /= float(drone_mask.max())

    comp_mask = np.where(
        (rfft_freqs >= SPATIAL_MIN_FREQ_HZ) & (rfft_freqs <= SPATIAL_MAX_FREQ_HZ),
        np.clip(1.0 - drone_mask, 0.0, 1.0),
        0.0,
    ).astype(np.float32)

    mel_demo = np.zeros(64, dtype=np.float32)
    for idx in (6, 11, 16, 20, 24):
        mel_demo += np.exp(-0.5 * ((np.arange(64) - idx) / 1.8) ** 2).astype(np.float32)
    mel_demo /= float(mel_demo.max())

    def synth_4ch(mono: np.ndarray, az_deg: float) -> np.ndarray:
        spec = np.fft.rfft(mono, n=n_samples)
        freqs = np.fft.rfftfreq(n_samples, d=1.0 / sr)
        taus = compute_mic_delays(az_deg)
        shifted = spec[None, :] * np.exp(1j * 2.0 * np.pi * taus[:, None] * freqs[None, :])
        return np.fft.irfft(shifted, n=n_samples, axis=-1).T.astype(np.float32)

    step = 0
    last_srp_norm = np.zeros_like(srp.grid_deg, dtype=np.float32)

    while not stop_event.is_set():
        t0 = time.time()
        true_drone_az = (35.0 + step * 7.5) % 360.0
        true_interf_az = (215.0 - step * 1.5) % 360.0

        # Every 24 steps (~8.4 s), briefly drop out the drone for 3 steps to demo STALE hold
        drone_present = (step % 24) not in (19, 20, 21)

        white = rng.standard_normal(n_samples)
        W = np.fft.rfft(white)
        wf = np.fft.rfftfreq(n_samples, d=1.0 / sr)
        W[~((wf >= 1150.0) & (wf <= 2350.0))] = 0.0
        interf_mono = 0.30 * (np.fft.irfft(W, n=n_samples) / (np.std(white) + 1e-12))
        mix_4ch = synth_4ch(interf_mono, true_interf_az)

        if drone_present:
            drone_mono = np.zeros(n_samples, dtype=np.float64)
            for k, f0 in enumerate(drone_harmonics_hz, start=1):
                ph = rng.uniform(0.0, 2.0 * np.pi)
                drone_mono += (1.0 / (0.7 + 0.3 * k)) * np.sin(2.0 * np.pi * f0 * t_vec + ph)
            drone_mono = 0.05 * (drone_mono / (np.std(drone_mono) + 1e-12))
            mix_4ch = mix_4ch + synth_4ch(drone_mono, true_drone_az)
            pred_label = "Drone"
            pred_conf = float(np.clip(0.88 + 0.06 * rng.standard_normal(), 0.65, 0.99))
            drone_prob = pred_conf
        else:
            pred_label = "Noise"
            pred_conf = float(np.clip(0.84 + 0.05 * rng.standard_normal(), 0.60, 0.96))
            drone_prob = 1.0 - pred_conf

        mix_4ch += 0.003 * rng.standard_normal(mix_4ch.shape).astype(np.float32)
        X_stft = stft_multichannel(mix_4ch)

        interf_res = srp.estimate(X_stft, freq_mask_rfft=comp_mask)
        if drone_present:
            drone_res = srp.estimate(X_stft, freq_mask_rfft=drone_mask)
            smoothed_az, is_stale = tracker.update(drone_res.azimuth_deg, valid=True)
            raw_az = drone_res.azimuth_deg
            spatial_conf = drone_res.confidence
            last_srp_norm = _normalize_spectrum(drone_res.spectrum)
            mask_vis = mel_demo
        else:
            smoothed_az, is_stale = tracker.update(None, valid=False)
            raw_az = None
            spatial_conf = 0.0
            last_srp_norm = last_srp_norm * 0.55
            mask_vis = mel_demo * 0.15

        pkt = TrackerFrame(
            timestamp=time.time(),
            pred_label=pred_label,
            pred_conf=pred_conf,
            drone_prob=drone_prob,
            is_drone=drone_present,
            drone_az_deg=smoothed_az,
            raw_drone_az_deg=raw_az,
            is_stale=is_stale,
            spatial_conf=spatial_conf,
            interferer_az_deg=interf_res.azimuth_deg,
            interferer_conf=interf_res.confidence,
            srp_grid_deg=srp.grid_deg,
            srp_spectrum=last_srp_norm.copy(),
            freq_mask_64=mask_vis.copy(),
        )
        _push_latest(frame_queue, pkt)
        step += 1

        elapsed = time.time() - t0
        stop_event.wait(max(0.05, 0.35 - elapsed))


def _push_latest(q: "queue.Queue[TrackerFrame]", item: TrackerFrame) -> None:
    while q.qsize() >= 3:
        try:
            q.get_nowait()
        except queue.Empty:
            break
    q.put(item)


# =====================================================================
# TKINTER POLAR COMPASS & TIMELINE DASHBOARD
# =====================================================================
class AzimuthDashboardApp:
    BG = "#0f172a"
    PANEL = "#1e293b"
    BORDER = "#334155"
    TEXT = "#f8fafc"
    MUTED = "#94a3b8"
    DRONE_COLOR = "#22d3ee"       # cyan
    DRONE_STALE = "#f59e0b"       # amber when held/stale
    LOBE_FILL = "#164e63"
    LOBE_OUTLINE = "#06b6d4"
    INTERF_COLOR = "#f43f5e"      # rose/red for loud interferer
    GOOD_GREEN = "#10b981"

    def __init__(
        self,
        root: tk.Tk,
        frame_queue: "queue.Queue[TrackerFrame]",
        stop_event: threading.Event,
        mode_label: str,
        error_holder: list,
    ):
        self.root = root
        self.frame_queue = frame_queue
        self.stop_event = stop_event
        self.error_holder = error_holder

        self.root.title(f"Drone Azimuth Beamforming Tracker ({mode_label})")
        self.root.configure(bg=self.BG)
        self.root.geometry("980x640")
        self.root.minsize(860, 560)

        self.history: Deque[tuple[float, Optional[float], Optional[float], bool]] = deque(maxlen=90)
        self.latest_frame: Optional[TrackerFrame] = None

        self._build_layout(mode_label)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._poll()

    def _build_layout(self, mode_label: str) -> None:
        # Top header bar
        header = tk.Frame(self.root, bg=self.BG, padx=18, pady=12)
        header.pack(fill=tk.X)

        tk.Label(
            header,
            text="CNN-Guided Drone Azimuth Tracker",
            fg=self.TEXT,
            bg=self.BG,
            font=("Segoe UI", 16, "bold"),
        ).pack(side=tk.LEFT)

        self.mode_badge = tk.Label(
            header,
            text=f"  {mode_label}  ",
            fg=self.BG,
            bg=self.DRONE_COLOR if "LIVE" in mode_label else self.DRONE_STALE,
            font=("Segoe UI", 9, "bold"),
            padx=6,
            pady=2,
        )
        self.mode_badge.pack(side=tk.RIGHT)

        # Main two-column body
        body = tk.Frame(self.root, bg=self.BG, padx=16, pady=4)
        body.pack(fill=tk.BOTH, expand=True)
        body.columnconfigure(0, weight=5)
        body.columnconfigure(1, weight=4)
        body.rowconfigure(0, weight=1)

        # Left card: 360 Polar Compass
        left_card = tk.Frame(body, bg=self.PANEL, highlightbackground=self.BORDER, highlightthickness=1)
        left_card.grid(row=0, column=0, sticky="nsew", padx=(0, 10), pady=4)

        tk.Label(
            left_card,
            text="360° Array Azimuth  (doc/doa.jpg view: 0° USB bottom, clockwise)",
            fg=self.MUTED,
            bg=self.PANEL,
            font=("Segoe UI", 10),
             pady=8,
        ).pack(fill=tk.X)

        self.polar_canvas = tk.Canvas(left_card, bg=self.PANEL, highlightthickness=0)
        self.polar_canvas.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))
        self.polar_canvas.bind("<Configure>", lambda _e: self._redraw())

        # Right column: Readouts + Rolling Azimuth History + CNN Mask
        right_col = tk.Frame(body, bg=self.BG)
        right_col.grid(row=0, column=1, sticky="nsew", pady=4)
        right_col.rowconfigure(1, weight=3)
        right_col.rowconfigure(2, weight=2)
        right_col.columnconfigure(0, weight=1)

        # Readout cards
        metrics_card = tk.Frame(right_col, bg=self.PANEL, highlightbackground=self.BORDER, highlightthickness=1, padx=14, pady=12)
        metrics_card.grid(row=0, column=0, sticky="ew", pady=(0, 10))
        metrics_card.columnconfigure(0, weight=1)
        metrics_card.columnconfigure(1, weight=1)

        tk.Label(metrics_card, text="DRONE AZIMUTH", fg=self.MUTED, bg=self.PANEL, font=("Segoe UI", 9, "bold")).grid(row=0, column=0, sticky="w")
        tk.Label(metrics_card, text="CNN DETECTOR", fg=self.MUTED, bg=self.PANEL, font=("Segoe UI", 9, "bold")).grid(row=0, column=1, sticky="w")

        self.az_value_lbl = tk.Label(metrics_card, text="---°", fg=self.DRONE_COLOR, bg=self.PANEL, font=("Consolas", 28, "bold"))
        self.az_value_lbl.grid(row=1, column=0, sticky="w", pady=(2, 4))

        self.cnn_status_lbl = tk.Label(metrics_card, text="Waiting...", fg=self.MUTED, bg=self.PANEL, font=("Segoe UI", 16, "bold"))
        self.cnn_status_lbl.grid(row=1, column=1, sticky="w", pady=(2, 4))

        self.sub_metrics_lbl = tk.Label(
            metrics_card,
            text="Spatial Conf: --   |   Interferer: --",
            fg=self.TEXT,
            bg=self.PANEL,
            font=("Consolas", 10),
        )
        self.sub_metrics_lbl.grid(row=2, column=0, columnspan=2, sticky="w", pady=(4, 0))

        # Rolling azimuth timeline
        hist_card = tk.Frame(right_col, bg=self.PANEL, highlightbackground=self.BORDER, highlightthickness=1)
        hist_card.grid(row=1, column=0, sticky="nsew", pady=(0, 10))
        tk.Label(
            hist_card,
            text="Azimuth History (deg)  —  Cyan: Drone   Rose: Loud Interferer",
            fg=self.MUTED,
            bg=self.PANEL,
            font=("Segoe UI", 9),
            pady=6,
        ).pack(fill=tk.X)
        self.hist_canvas = tk.Canvas(hist_card, bg=self.PANEL, highlightthickness=0, height=160)
        self.hist_canvas.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 8))
        self.hist_canvas.bind("<Configure>", lambda _e: self._redraw())

        # CNN 64-Mel Frequency Mask bar chart
        mask_card = tk.Frame(right_col, bg=self.PANEL, highlightbackground=self.BORDER, highlightthickness=1)
        mask_card.grid(row=2, column=0, sticky="nsew")
        tk.Label(
            mask_card,
            text="CNN Drone Frequency Mask (64 Mel Bands: Grad-CAM × Class Prior)",
            fg=self.MUTED,
            bg=self.PANEL,
            font=("Segoe UI", 9),
            pady=6,
        ).pack(fill=tk.X)
        self.mask_canvas = tk.Canvas(mask_card, bg=self.PANEL, highlightthickness=0, height=95)
        self.mask_canvas.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 8))
        self.mask_canvas.bind("<Configure>", lambda _e: self._redraw())

    @staticmethod
    def _az_to_screen_xy(az_deg: float, cx: float, cy: float, radius: float) -> tuple[float, float]:
        """
        Convert doc/doa.jpg azimuth to screen coordinates:
          - 0 deg   -> bottom (cx, cy + radius) [USB connector]
          - 90 deg  -> left   (cx - radius, cy)
          - 180 deg -> top    (cx, cy - radius) [Opposite USB]
          - 270 deg -> right  (cx + radius, cy)
        Increasing clockwise!
        """
        rad = math.radians(az_deg)
        x = cx - radius * math.sin(rad)
        y = cy + radius * math.cos(rad)
        return x, y

    def _poll(self) -> None:
        if self.error_holder:
            err_text = self.error_holder[0]
            self.cnn_status_lbl.configure(text="Device Error", fg=self.INTERF_COLOR)
            self.sub_metrics_lbl.configure(text=err_text.splitlines()[0][:75], fg=self.INTERF_COLOR)
            self._draw_error_banner(err_text)
            return

        updated = False
        while True:
            try:
                frame = self.frame_queue.get_nowait()
                self.latest_frame = frame
                self.history.append(
                    (frame.timestamp, frame.drone_az_deg, frame.interferer_az_deg, frame.is_stale)
                )
                updated = True
            except queue.Empty:
                break

        if updated:
            self._update_labels()
            self._redraw()

        if not self.stop_event.is_set():
            self.root.after(45, self._poll)

    def _draw_error_banner(self, message: str) -> None:
        c = self.polar_canvas
        c.delete("all")
        w = max(c.winfo_width(), 300)
        h = max(c.winfo_height(), 300)
        c.create_text(
            w / 2,
            h / 2,
            text=message,
            fill=self.INTERF_COLOR,
            font=("Consolas", 10),
            width=w - 40,
            justify=tk.CENTER,
        )

    def _update_labels(self) -> None:
        f = self.latest_frame
        if f is None:
            return

        if f.drone_az_deg is None:
            self.az_value_lbl.configure(text="---°", fg=self.MUTED)
        elif f.is_stale:
            self.az_value_lbl.configure(text=f"{f.drone_az_deg:05.1f}°", fg=self.DRONE_STALE)
        else:
            self.az_value_lbl.configure(text=f"{f.drone_az_deg:05.1f}°", fg=self.DRONE_COLOR)

        if f.is_drone:
            self.cnn_status_lbl.configure(
                text=f"DRONE ({f.pred_conf * 100:.0f}%)",
                fg=self.GOOD_GREEN,
            )
        else:
            tag = " [HOLD]" if (f.drone_az_deg is not None and f.is_stale) else ""
            self.cnn_status_lbl.configure(
                text=f"{f.pred_label.upper()} ({f.pred_conf * 100:.0f}%){tag}",
                fg=self.DRONE_STALE if tag else self.MUTED,
            )

        interf_txt = (
            f"{f.interferer_az_deg:05.1f}° (conf {f.interferer_conf:.2f})"
            if f.interferer_az_deg is not None
            else "none"
        )
        self.sub_metrics_lbl.configure(
            text=f"Spatial Conf: {f.spatial_conf:.2f}   |   Interferer: {interf_txt}",
            fg=self.TEXT,
        )

    def _redraw(self) -> None:
        self._draw_polar()
        self._draw_history()
        self._draw_mask()

    def _draw_polar(self) -> None:
        c = self.polar_canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 60 or h < 60:
            return

        cx, cy = w / 2.0, h / 2.0
        radius = min(w, h) * 0.39

        # Range rings
        for frac in (0.33, 0.66, 1.0):
            r = radius * frac
            c.create_oval(
                cx - r,
                cy - r,
                cx + r,
                cy + r,
                outline=self.BORDER,
                width=2 if frac == 1.0 else 1,
                dash=() if frac == 1.0 else (3, 4),
            )

        # Spokes + degree ticks every 30 deg
        cardinal_labels = {
            0: "0° (USB)",
            90: "90° (L)",
            180: "180°",
            270: "270° (R)",
        }
        for deg in range(0, 360, 30):
            x_end, y_end = self._az_to_screen_xy(deg, cx, cy, radius)
            c.create_line(cx, cy, x_end, y_end, fill=self.BORDER, width=1)
            lbl_r = radius + (20 if deg in cardinal_labels else 14)
            lx, ly = self._az_to_screen_xy(deg, cx, cy, lbl_r)
            txt = cardinal_labels.get(deg, f"{deg}°")
            c.create_text(
                lx,
                ly,
                text=txt,
                fill=self.TEXT if deg in cardinal_labels else self.MUTED,
                font=("Segoe UI", 9, "bold") if deg in cardinal_labels else ("Segoe UI", 8),
            )

        f = self.latest_frame
        if f is not None and len(f.srp_spectrum) == len(f.srp_grid_deg):
            # SRP-PHAT polar lobe polygon
            pts: list[float] = []
            for deg, val in zip(f.srp_grid_deg, f.srp_spectrum):
                r_val = radius * (0.08 + 0.88 * float(val))
                px, py = self._az_to_screen_xy(float(deg), cx, cy, r_val)
                pts.extend([px, py])
            if len(pts) >= 6:
                c.create_polygon(
                    pts,
                    fill=self.LOBE_FILL,
                    outline=self.LOBE_OUTLINE,
                    width=2,
                    smooth=True,
                )

            # Interferer marker on perimeter (rose diamond/dashed vector)
            if f.interferer_az_deg is not None:
                ix, iy = self._az_to_screen_xy(f.interferer_az_deg, cx, cy, radius * 0.92)
                c.create_line(cx, cy, ix, iy, fill=self.INTERF_COLOR, width=2, dash=(5, 4))
                c.create_oval(ix - 6, iy - 6, ix + 6, iy + 6, fill=self.INTERF_COLOR, outline="")
                c.create_text(
                    ix,
                    iy - 13,
                    text=f"Interf {f.interferer_az_deg:.0f}°",
                    fill=self.INTERF_COLOR,
                    font=("Segoe UI", 8, "bold"),
                )

            # Raw unsmoothed peak dot
            if f.raw_drone_az_deg is not None:
                rx, ry = self._az_to_screen_xy(f.raw_drone_az_deg, cx, cy, radius)
                c.create_oval(rx - 4, ry - 4, rx + 4, ry + 4, fill=self.TEXT, outline="")

            # Smoothed Drone Azimuth primary arrow
            if f.drone_az_deg is not None:
                arrow_color = self.DRONE_STALE if f.is_stale else self.DRONE_COLOR
                ax, ay = self._az_to_screen_xy(f.drone_az_deg, cx, cy, radius * 0.96)
                c.create_line(
                    cx,
                    cy,
                    ax,
                    ay,
                    fill=arrow_color,
                    width=4,
                    arrow=tk.LAST,
                    arrowshape=(14, 16, 6),
                )
                c.create_oval(ax - 7, ay - 7, ax + 7, ay + 7, outline=arrow_color, width=2)

        # Center PCB hub + 4 MEMS microphone dots
        hub_r = 14
        c.create_oval(cx - hub_r, cy - hub_r, cx + hub_r, cy + hub_r, fill=self.BG, outline=self.TEXT, width=2)
        for m_deg in (45, 135, 225, 315):
            mx, my = self._az_to_screen_xy(m_deg, cx, cy, hub_r * 0.65)
            c.create_oval(mx - 2, my - 2, mx + 2, my + 2, fill=self.DRONE_COLOR, outline="")

    def _draw_history(self) -> None:
        c = self.hist_canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 60 or h < 40:
            return

        pad_l, pad_r, pad_t, pad_b = 38, 12, 10, 18
        pw = max(w - pad_l - pad_r, 10)
        ph = max(h - pad_t - pad_b, 10)

        # Horizontal degree guide lines
        for deg in (0, 90, 180, 270, 360):
            y = pad_t + ph * (1.0 - deg / 360.0)
            c.create_line(pad_l, y, pad_l + pw, y, fill=self.BORDER, dash=(2, 4))
            c.create_text(pad_l - 6, y, text=f"{deg}°", fill=self.MUTED, anchor="e", font=("Consolas", 8))

        if not self.history:
            return

        n = self.history.maxlen or len(self.history)
        items = list(self.history)

        for idx, (_ts, d_az, i_az, stale) in enumerate(items):
            x = pad_l + (idx / max(n - 1, 1)) * pw
            if i_az is not None:
                yi = pad_t + ph * (1.0 - (i_az % 360.0) / 360.0)
                c.create_oval(x - 2.5, yi - 2.5, x + 2.5, yi + 2.5, fill=self.INTERF_COLOR, outline="")
            if d_az is not None:
                yd = pad_t + ph * (1.0 - (d_az % 360.0) / 360.0)
                col = self.DRONE_STALE if stale else self.DRONE_COLOR
                c.create_oval(x - 3.2, yd - 3.2, x + 3.2, yd + 3.2, fill=col, outline="")

    def _draw_mask(self) -> None:
        c = self.mask_canvas
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 60 or h < 30:
            return

        pad_x, pad_t, pad_b = 12, 6, 16
        pw = max(w - 2 * pad_x, 10)
        ph = max(h - pad_t - pad_b, 10)

        c.create_line(pad_x, pad_t + ph, pad_x + pw, pad_t + ph, fill=self.BORDER)
        c.create_text(pad_x, h - 7, text="180 Hz", fill=self.MUTED, anchor="w", font=("Consolas", 8))
        c.create_text(pad_x + pw * 0.45, h - 7, text="~2.8 kHz DOA alias limit", fill=self.MUTED, font=("Consolas", 8))
        c.create_text(pad_x + pw, h - 7, text="11 kHz", fill=self.MUTED, anchor="e", font=("Consolas", 8))

        f = self.latest_frame
        if f is None or len(f.freq_mask_64) == 0:
            return

        nb = len(f.freq_mask_64)
        bar_w = pw / nb
        for i, val in enumerate(f.freq_mask_64):
            bh = float(np.clip(val, 0.0, 1.0)) * ph
            x0 = pad_x + i * bar_w
            x1 = x0 + max(bar_w - 1.0, 1.0)
            y0 = pad_t + ph - bh
            y1 = pad_t + ph
            # Cyan for alias-free spatial DOA bins (180..2800 Hz ~ mel bins 3..38)
            col = self.DRONE_COLOR if (3 <= i <= 38) else self.BORDER
            c.create_rectangle(x0, y0, x1, y1, fill=col, outline="")

    def _on_close(self) -> None:
        self.stop_event.set()
        self.root.destroy()


# =====================================================================
# CLI ENTRY POINT
# =====================================================================
def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Live GUI Dashboard for CNN-guided Drone Azimuth Tracking"
    )
    parser.add_argument(
        "--demo",
        action="store_true",
        help="Run with a synthesized orbiting drone + louder interferer (no ReSpeaker required)",
    )
    parser.add_argument(
        "--device",
        default=None,
        help="Input audio device index or substring (auto-detects reSpeaker / XVF3800)",
    )
    parser.add_argument(
        "--output-device",
        default=None,
        help="Optional output audio device index/name when --play is enabled",
    )
    parser.add_argument(
        "--list-devices",
        action="store_true",
        help="List PortAudio devices and exit",
    )
    parser.add_argument(
        "--configure-raw",
        action="store_true",
        help="Route raw mics 0-3 onto USB channels 3-6 via python_control/xvf_host.py at startup",
    )
    parser.add_argument(
        "--play",
        action="store_true",
        help="Monitor the frequency-masked mono drone beam on audio output",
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
        help=f"Calibration rotation in degrees (default: {AZIMUTH_OFFSET_DEG})",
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

    frame_queue: "queue.Queue[TrackerFrame]" = queue.Queue(maxsize=4)
    stop_event = threading.Event()
    error_holder: list[str] = []

    def worker_entry() -> None:
        try:
            if args.demo:
                run_demo_worker(args, frame_queue, stop_event)
            else:
                run_live_worker(args, frame_queue, stop_event)
        except BaseException as exc:
            error_holder.append(str(exc))

    mode_label = "DEMO SIMULATION" if args.demo else "LIVE 4-MIC RAW"
    worker = threading.Thread(target=worker_entry, daemon=True)
    worker.start()

    root = tk.Tk()
    _app = AzimuthDashboardApp(
        root=root,
        frame_queue=frame_queue,
        stop_event=stop_event,
        mode_label=mode_label,
        error_holder=error_holder,
    )
    try:
        root.mainloop()
    finally:
        stop_event.set()
        worker.join(timeout=1.5)


if __name__ == "__main__":
    main()
