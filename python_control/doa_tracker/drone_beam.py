"""Dedicated 4-microphone SRP-PHAT drone beamformer on the reSpeaker XVF3800.

Runs alongside the XVF3800's built-in human speech focus beam (`auto_beam`):
- Speech focus beam (XVF3800 hardware VAD + `AEC_AZIMUTH_VALUES[3]`) handles voice.
- This module captures the 4 individual pre-amplified linear microphones (Category 3,
  sources 0-3) at 16 kHz over USB audio and runs an alias-free [200, 2600] Hz
  Excess-SNR + Harmonic-Comb + Coherence-weighted SRP-PHAT beamformer designed
  specifically for loud, continuous drone propeller & rotor noise.

Supports both reSpeaker XVF3800 USB firmwares automatically without reflashing:
- 6-channel 16 kHz firmware (`max_input_channels >= 6`): reads USB channels 3-6
  (`AUDIO_MGR_OP_CH3..CH6 = [3, 0..3]`), leaving stereo speech channels 1-2 untouched.
- 2-channel 48 kHz firmware (`max_input_channels == 2`): uses XVF3800 packed 3x16 kHz
  multiplexing (`L = [Mic0, Mic1, Mic2]`, `R = [Mic3, Silence, Silence]`) with
  self-synchronizing zero-slot framing.
"""

from __future__ import annotations

import collections
import logging
import math
import queue
import threading
import time

import numpy as np

log = logging.getLogger(__name__)

RAW_SR = 16000
PACKED_SR = 48000
N_FFT = 1024
STFT_HOP = 256
SPEED_OF_SOUND = 343.0
REOPEN_S = 5.0
STALL_S = 3.0
RESPEAKER_WORDS = ("respeaker", "xvf")

DEFAULT_MIC_POSITIONS_M = np.array(
    [
        [0.0333, -0.0333, 0.0],
        [0.0333, 0.0333, 0.0],
        [-0.0333, 0.0333, 0.0],
        [-0.0333, -0.0333, 0.0],
    ],
    dtype=np.float64,
)

PORTAUDIO_LOCK = threading.RLock()
_ACTIVE_STREAMS = 0


def register_stream() -> None:
    global _ACTIVE_STREAMS
    with PORTAUDIO_LOCK:
        _ACTIVE_STREAMS += 1


def unregister_stream() -> None:
    global _ACTIVE_STREAMS
    with PORTAUDIO_LOCK:
        _ACTIVE_STREAMS = max(0, _ACTIVE_STREAMS - 1)


def can_rescan_portaudio() -> bool:
    with PORTAUDIO_LOCK:
        return _ACTIVE_STREAMS == 0


def wrap180(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


def circular_mean_deg(angles: list[float]) -> float:
    s = sum(math.sin(math.radians(a)) for a in angles)
    c = sum(math.cos(math.radians(a)) for a in angles)
    if s * s + c * c < 1e-12:
        return angles[-1] % 360.0
    return math.degrees(math.atan2(s, c)) % 360.0


def find_respeaker_audio(sd, selector: str | int = "auto") -> tuple[int, str, int] | None:
    """Return `(device_index, name, max_input_channels)` for the reSpeaker USB audio input."""
    devices = sd.query_devices()
    if isinstance(selector, int):
        if 0 <= selector < len(devices) and int(devices[selector].get("max_input_channels", 0)) >= 2:
            return selector, str(devices[selector]["name"]).strip(), int(devices[selector]["max_input_channels"])
        return None
    sel = str(selector).strip().lower()
    candidates = []
    for idx, dev in enumerate(devices):
        max_in = int(dev.get("max_input_channels", 0))
        if max_in < 2:
            continue
        name = str(dev.get("name", ""))
        lower = name.lower()
        if sel != "auto":
            if sel in lower:
                candidates.append((max_in >= 6, max_in, idx, name.strip()))
        elif any(w in lower for w in RESPEAKER_WORDS):
            candidates.append((max_in >= 6, max_in, idx, name.strip()))
    if not candidates:
        return None
    candidates.sort(reverse=True)
    _, max_in, idx, name = candidates[0]
    return idx, name, max_in


class PackedStereoUnpacker:
    """Unpack 48 kHz stereo `[Mic0, Mic1, Mic2]` / `[Mic3, 0, 0]` into `(N, 4)` at 16 kHz."""

    def __init__(self):
        self._carry = np.zeros((0, 2), dtype=np.float32)
        self._phase: int | None = None

    def reset(self) -> None:
        self._carry = np.zeros((0, 2), dtype=np.float32)
        self._phase = None

    def feed(self, stereo_48k: np.ndarray) -> np.ndarray:
        buf = np.concatenate((self._carry, np.asarray(stereo_48k, dtype=np.float32)), axis=0)
        if len(buf) < 9:
            self._carry = buf
            return np.zeros((0, 4), dtype=np.float32)

        # R channel carries [Mic3, Silence, Silence]; the active sub-slot has >>100x energy.
        usable = (len(buf) // 3) * 3
        r_reshaped = buf[:usable, 1].reshape(-1, 3)
        energies = np.mean(r_reshaped * r_reshaped, axis=0)
        best = int(np.argmax(energies))
        med_other = float(np.sort(energies)[1])
        if energies[best] > max(1e-11, 8.0 * med_other):
            self._phase = best
        elif self._phase is None:
            self._phase = best

        phase = self._phase
        trimmed = buf[phase:]
        n_triplets = len(trimmed) // 3
        if n_triplets <= 0:
            self._carry = buf
            return np.zeros((0, 4), dtype=np.float32)

        used_end = phase + n_triplets * 3
        self._carry = buf[used_end:]
        block = trimmed[: n_triplets * 3].reshape(n_triplets, 3, 2)
        out = np.empty((n_triplets, 4), dtype=np.float32)
        out[:, 0] = block[:, 0, 0]
        out[:, 1] = block[:, 1, 0]
        out[:, 2] = block[:, 2, 0]
        out[:, 3] = block[:, 0, 1]
        return out


class DroneSrpPhat:
    """Alias-free [200, 2600] Hz Excess-SNR + Harmonic-Comb + Coherence SRP-PHAT."""

    def __init__(
        self,
        min_freq_hz: float = 200.0,
        max_freq_hz: float = 2600.0,
        mic_positions: np.ndarray = DEFAULT_MIC_POSITIONS_M,
    ):
        self.sr = RAW_SR
        self.n_fft = N_FFT
        self.hop = STFT_HOP
        self.min_freq_hz = float(min_freq_hz)
        self.max_freq_hz = float(max_freq_hz)
        self.window = np.hanning(self.n_fft).astype(np.float32)
        self.freqs = np.fft.rfftfreq(self.n_fft, d=1.0 / self.sr)
        self.active_bins = np.where(
            (self.freqs >= self.min_freq_hz) & (self.freqs <= self.max_freq_hz)
        )[0]
        self.active_freqs = self.freqs[self.active_bins].astype(np.float32)
        self.grid_deg = np.arange(0.0, 360.0, 1.0, dtype=np.float64)
        self.noise_psd: np.ndarray | None = None
        self.noise_frames = 0
        self._set_geometry(mic_positions)

    def _set_geometry(self, mic_positions: np.ndarray) -> None:
        pos = np.asarray(mic_positions, dtype=np.float64)
        if pos.shape != (4, 3):
            pos = DEFAULT_MIC_POSITIONS_M.copy()
        self.mic_positions = pos
        theta = np.deg2rad(self.grid_deg)
        u = np.stack([np.cos(theta), np.sin(theta), np.zeros_like(theta)], axis=-1)  # (360, 3)
        taus = (u @ pos.T) / SPEED_OF_SOUND  # (360, 4)
        pairs_i, pairs_j = [], []
        for i in range(4):
            for j in range(i + 1, 4):
                pairs_i.append(i)
                pairs_j.append(j)
        self.pairs_i = np.array(pairs_i, dtype=np.int64)
        self.pairs_j = np.array(pairs_j, dtype=np.int64)
        delta_tau = taus[:, self.pairs_i] - taus[:, self.pairs_j]  # (360, 6)
        phase = -2.0 * np.pi * delta_tau[:, :, None] * self.active_freqs[None, None, :]
        self._steer_conj = np.exp(1j * phase).astype(np.complex64)

    def update_geometry_if_needed(self, mics_list) -> None:
        if not isinstance(mics_list, list) or len(mics_list) != 4:
            return
        try:
            arr = np.asarray(mics_list, dtype=np.float64)
        except (TypeError, ValueError):
            return
        if arr.shape == (4, 3) and np.all(np.isfinite(arr)):
            if not np.allclose(arr, self.mic_positions, atol=5e-4):
                self._set_geometry(arr)

    def estimate(
        self,
        mics_window: np.ndarray,
        peaks_hz: list[float] | None = None,
        learn_noise: bool = True,
    ) -> dict:
        """Estimate `(azimuth_deg, confidence, snr_db)` from `(N, 4)` 16 kHz linear mics."""
        x = np.asarray(mics_window, dtype=np.float32).T  # (4, N)
        x = x - np.mean(x, axis=1, keepdims=True)
        if x.shape[1] < self.n_fft:
            return {"azimuth_deg": None, "confidence": 0.0, "snr_db": 0.0}

        frames = np.lib.stride_tricks.sliding_window_view(x, self.n_fft, axis=1)[:, :: self.hop, :]
        spec = np.fft.rfft(frames * self.window[None, None, :], n=self.n_fft, axis=-1)  # (4, T, F)
        X_act = np.transpose(spec[:, :, self.active_bins], (0, 2, 1)).astype(np.complex64)  # (4, F_act, T)

        psd = np.mean(np.abs(X_act) ** 2, axis=(0, 2)).astype(np.float64) + 1e-18
        if self.noise_psd is None:
            self.noise_psd = psd.copy()
            self.noise_frames = 1
        elif learn_noise:
            self.noise_frames += 1
            alpha = 1.0 / self.noise_frames if self.noise_frames <= 15 else 0.02
            self.noise_psd = (1.0 - alpha) * self.noise_psd + alpha * psd

        band_snr_db = float(10.0 * np.log10(np.sum(psd) / max(float(np.sum(self.noise_psd)), 1e-18)))
        snr_bins_db = np.clip(10.0 * np.log10(psd / np.maximum(self.noise_psd, 1e-18)), 0.0, 35.0).astype(np.float32)

        # Emphasize loud frequency bins rising above the learned ambient room noise floor.
        w = np.maximum(0.05, snr_bins_db - 2.0) ** 1.5
        if peaks_hz:
            for f_peak in peaks_hz:
                if self.min_freq_hz <= f_peak <= self.max_freq_hz:
                    near = np.abs(self.active_freqs - float(f_peak)) <= 25.0
                    w[near] *= 2.5

        Xi = X_act[self.pairs_i]
        Xj = X_act[self.pairs_j]
        cross = Xi * np.conj(Xj)  # (6, F_act, T)
        mag = np.abs(cross)
        reg = max(1e-11, 0.05 * float(np.median(mag)))
        phat_mean = np.mean(cross / (mag + reg), axis=-1)  # (6, F_act)

        # Quadratic inter-frame phase coherence strongly suppresses diffuse indoor echoes.
        coherence_f = (np.mean(np.abs(phat_mean), axis=0) ** 2).astype(np.float32)
        eff_w = w * (0.15 + 0.85 * coherence_f)
        eff_sum = float(np.sum(eff_w))
        if eff_sum <= 1e-9:
            return {"azimuth_deg": None, "confidence": 0.0, "snr_db": round(band_snr_db, 1)}

        weighted_phat = phat_mean * (eff_w[None, :] / eff_sum)
        srp = np.einsum("pf,gpf->g", weighted_phat, self._steer_conj).real.astype(np.float32)

        n_grid = len(srp)
        peak_idx = int(np.argmax(srp))
        peak_val = float(srp[peak_idx])
        min_val = float(np.min(srp))
        dyn_range = peak_val - min_val
        if dyn_range <= 1e-6 or peak_val <= 1e-6:
            return {"azimuth_deg": None, "confidence": 0.0, "snr_db": round(band_snr_db, 1)}

        # Circular parabolic refinement around the 1-degree grid peak.
        left = float(srp[(peak_idx - 1) % n_grid])
        right = float(srp[(peak_idx + 1) % n_grid])
        denom = left - 2.0 * peak_val + right
        frac = 0.5 * (left - right) / denom if denom < -1e-9 else 0.0
        azimuth_deg = (float(self.grid_deg[peak_idx]) + max(-0.5, min(0.5, frac))) % 360.0

        coherence = float(np.clip(peak_val / 6.0, 0.0, 1.0))
        prev_s = np.roll(srp, 1)
        next_s = np.roll(srp, -1)
        is_local_max = (srp >= prev_s) & (srp >= next_s)
        dists = np.abs((self.grid_deg - azimuth_deg + 180.0) % 360.0 - 180.0)
        outside = srp[is_local_max & (dists > 20.0)]
        prominence = 1.0 if len(outside) == 0 else float(np.clip((peak_val - float(np.max(outside))) / (dyn_range + 1e-8), 0.0, 1.0))
        confidence = float(np.clip(math.sqrt(prominence) * coherence * 1.35, 0.0, 1.0))

        return {
            "azimuth_deg": round(azimuth_deg, 1),
            "confidence": round(confidence, 3),
            "snr_db": round(band_snr_db, 1),
        }


class DroneBeamModule:
    """Capture 4 linear mics from the reSpeaker and publish dedicated drone DoA at 10 Hz."""

    def __init__(self, cfg: dict, state):
        self.cfg = cfg
        self.state = state
        self.sd = None
        self.stream = None
        self.capture_mode = None  # "6ch-16k" or "2ch-48k-packed"
        self.device_name = None
        self.unpacker = PackedStereoUnpacker()
        self.beamformer = DroneSrpPhat(
            min_freq_hz=cfg["min_freq_hz"],
            max_freq_hz=cfg["max_freq_hz"],
        )
        self.window_samples = max(N_FFT, round(cfg["window_s"] * RAW_SR))
        self.hop_samples = max(256, round(cfg["hop_s"] * RAW_SR))
        self.ring = np.zeros((self.window_samples, 4), dtype=np.float32)
        self.collected = 0
        self.pending_hop = 0
        self.audio: "queue.Queue[np.ndarray]" = queue.Queue(maxsize=150)
        self.sustained_window: collections.deque[float | None] = collections.deque(
            maxlen=max(2, round(cfg["trigger_s"] / cfg["hop_s"]))
        )
        self.last_attempt = -math.inf
        self.last_audio = 0.0
        self.error = None
        self.latest_est = {"azimuth_deg": None, "confidence": 0.0, "snr_db": 0.0}
        self.sustained = False

    def run(self, stop: threading.Event) -> None:
        try:
            while not stop.is_set():
                now = time.monotonic()
                if self.stream is None:
                    if now - self.last_attempt >= REOPEN_S:
                        self._open(now)
                    if self.stream is None:
                        self._report()
                        stop.wait(0.5)
                    continue
                try:
                    raw_block = self.audio.get(timeout=0.5)
                except queue.Empty:
                    if now - self.last_audio > STALL_S or not self.stream.active:
                        self._fail("reSpeaker USB audio stream stalled")
                    continue
                self.last_audio = time.monotonic()
                mics = self.unpacker.feed(raw_block) if self.capture_mode == "2ch-48k-packed" else raw_block
                if len(mics) > 0:
                    self._process_mics(mics)
        finally:
            self._close()
            self.state.set_routing_mode(None)

    def _callback_6ch(self, indata, frames, time_info, status) -> None:
        try:
            self.audio.put_nowait(indata[:, 2:6].copy())
        except queue.Full:
            pass

    def _callback_2ch(self, indata, frames, time_info, status) -> None:
        try:
            self.audio.put_nowait(indata[:, :2].copy())
        except queue.Full:
            pass

    def _open(self, now: float) -> None:
        self.last_attempt = now
        try:
            if self.sd is None:
                import sounddevice
                self.sd = sounddevice
            elif can_rescan_portaudio():
                with PORTAUDIO_LOCK:
                    if _ACTIVE_STREAMS == 0:
                        self.sd._terminate()
                        self.sd._initialize()

            found = find_respeaker_audio(self.sd, self.cfg.get("device", "auto"))
            if found is None:
                raise RuntimeError("reSpeaker USB audio input not found")
            idx, name, max_ch = found
            if max_ch >= 6:
                mode = "6ch-16k"
                self.state.set_routing_mode("6ch")
                blocksize = max(256, round(RAW_SR * 0.04))
                stream = self.sd.InputStream(
                    device=idx, samplerate=RAW_SR, channels=6,
                    blocksize=blocksize, dtype="float32", callback=self._callback_6ch,
                )
            else:
                mode = "2ch-48k-packed"
                self.state.set_routing_mode("2ch_packed")
                self.unpacker.reset()
                blocksize = 3 * max(256, round(RAW_SR * 0.04))
                stream = self.sd.InputStream(
                    device=idx, samplerate=PACKED_SR, channels=2,
                    blocksize=blocksize, dtype="float32", callback=self._callback_2ch,
                )
            stream.start()
            register_stream()
            self.stream = stream
            self.capture_mode = mode
            self.device_name = name
            self.error = None
            self.collected = 0
            self.pending_hop = 0
            self.sustained_window.clear()
            self.sustained = False
            self.last_audio = time.monotonic()
            log.info("Drone 4-mic beamformer ready on %r (%s, %.0f-%.0f Hz)",
                     name, mode, self.cfg["min_freq_hz"], self.cfg["max_freq_hz"])
            self._report()
        except Exception as exc:
            if str(exc) != self.error:
                log.warning("Drone 4-mic beamformer unavailable: %s", exc)
            self.error = str(exc)
            self.stream = None

    def _process_mics(self, mics: np.ndarray) -> None:
        offset = 0
        total = len(mics)
        while offset < total:
            step = min(total - offset, self.hop_samples - self.pending_hop)
            chunk = mics[offset : offset + step]
            offset += step
            if step >= self.window_samples:
                self.ring[:] = chunk[-self.window_samples :]
            else:
                self.ring = np.roll(self.ring, -step, axis=0)
                self.ring[-step:] = chunk
            self.collected = min(self.window_samples, self.collected + step)
            self.pending_hop += step
            if self.pending_hop >= self.hop_samples:
                self.pending_hop = 0
                if self.collected >= self.window_samples:
                    self._evaluate_hop()

    def _evaluate_hop(self) -> None:
        snap = self.state.latest()
        self.beamformer.update_geometry_if_needed(snap.get("mics"))
        servo_muted = bool(snap.get("servo_muted"))
        speech = bool(snap.get("speech"))
        ac = (snap.get("modules") or {}).get("acoustic") or {}
        ac_drone = bool(ac.get("detected") or ac.get("cnn_detected") or ac.get("bpf_detected"))
        peaks_hz = ac.get("peaks_hz") if isinstance(ac.get("peaks_hz"), list) else None

        learn_noise = (not servo_muted) and (not ac_drone) and (not self.sustained) and (not speech)
        est = self.beamformer.estimate(self.ring, peaks_hz=peaks_hz, learn_noise=learn_noise)
        self.latest_est = est

        # Sustained loud non-speech directional drone signature on the 4-mic array itself.
        loud_hit = (
            (not servo_muted)
            and (not speech)
            and est["azimuth_deg"] is not None
            and est["snr_db"] >= self.cfg["trigger_snr_db"]
            and est["confidence"] >= self.cfg["min_confidence"]
        )
        self.sustained_window.append(est["azimuth_deg"] if loud_hit else None)
        if len(self.sustained_window) == self.sustained_window.maxlen and all(a is not None for a in self.sustained_window):
            vals = [float(a) for a in self.sustained_window if a is not None]
            mean_a = circular_mean_deg(vals)
            self.sustained = max(abs(wrap180(a - mean_a)) for a in vals) <= 25.0
        else:
            self.sustained = False

        self._report()

    def _report(self) -> None:
        ready = self.stream is not None
        est = self.latest_est
        self.state.set_module("drone_beam", {
            "enabled": True,
            "ready": ready,
            "device": self.device_name if ready else None,
            "mode": self.capture_mode if ready else None,
            "azimuth_deg": est["azimuth_deg"] if ready else None,
            "confidence": est["confidence"] if ready else 0.0,
            "confident": bool(ready and est["azimuth_deg"] is not None and est["confidence"] >= self.cfg["min_confidence"]),
            "snr_db": est["snr_db"] if ready else 0.0,
            "sustained": bool(ready and self.sustained),
            "band_hz": [self.cfg["min_freq_hz"], self.cfg["max_freq_hz"]],
            "error": self.error,
        })

    def _fail(self, message: str) -> None:
        log.warning("Drone 4-mic beamformer: %s", message)
        self.error = message
        self._close()
        self._report()

    def _close(self) -> None:
        if self.stream is not None:
            try:
                self.stream.abort()
                self.stream.close()
            except Exception:
                pass
            unregister_stream()
            self.stream = None
        self.sustained = False
        self.sustained_window.clear()
        while not self.audio.empty():
            try:
                self.audio.get_nowait()
            except queue.Empty:
                break
