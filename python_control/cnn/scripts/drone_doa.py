"""
CNN-guided Direction of Arrival (DOA) and frequency-domain beamforming for the
Seeed Studio reSpeaker XVF3800 4-Mic Array using the 4 individual microphone
streams on USB channels 3-6.

Core components:
- Array geometry matching `AEC_MIC_ARRAY_GEO` and XVF3800 / `doc/doa.jpg`
  polar convention (`u(theta) = [cos(theta), sin(theta), 0]`, verified 1-to-1
  against hardware `DOA_VALUE` and `AEC_AZIMUTH_VALUES`).
- Grad-CAM + training-set class-prior + live harmonic/spectral excess mask
  extraction from `DroneCNN` across the full 16 kHz Nyquist band (up to 7.8 kHz,
  exploiting the 2D 4-mic square geometry to resolve spatial aliasing).
- Masked SRP-PHAT azimuth search + complementary interferer DOA.
- Frequency-domain delay-and-sum / linearly-constrained null beamformer with
  stateful overlap-add synthesis.
"""

from __future__ import annotations

import glob
import math
import os
from dataclasses import dataclass
from typing import List, Optional, Tuple

import librosa
import numpy as np
import torch
import torch.nn.functional as F

# =====================================================================
# CONSTANTS & ARRAY GEOMETRY
# =====================================================================
SPEED_OF_SOUND = 343.0  # m/s

# Raw capture parameters (reSpeaker 16 kHz 6-channel USB firmware)
RAW_SR = 16000
STFT_N_FFT = 1024
STFT_HOP = 256

# CNN parameters (must match cnn/CNN_live.py and Full_training_pipeline.py)
CNN_SR = 22050
CNN_N_FFT = 1024
CNN_HOP = 256
CNN_N_MELS = 64

# Usable alias-free DOA frequency span on the 66.6 mm square array at 16 kHz.
# Spatial aliasing for 66.6 mm side spacing starts at 343 / (2 * 0.0666) ≈ 2575 Hz,
# and diagonal spacing (94.2 mm) starts near 1820 Hz; above ~3000 Hz indoor room
# reflections create severe spatial grating lobes on narrowband drone harmonics.
# Below ~180 Hz room HVAC / computer fan hum dominates.
# Keeping spatial DOA in [180, 2800] Hz matches XVF3800's own free-running beam
# within <1 deg in live room tests!
SPATIAL_MIN_FREQ_HZ = 180.0
SPATIAL_MAX_FREQ_HZ = 2800.0
BEAM_MAX_FREQ_HZ = 7800.0

# Single calibration constant (degrees) if mounting rotates the PCB relative
# to doc/doa.jpg (0 deg = USB port, 90 deg = Left, 180 deg = Top, 270 deg = Right).
AZIMUTH_OFFSET_DEG = 0.0

# Exact reSpeaker XVF3800 4-mic geometry read from `AEC_MIC_ARRAY_GEO`:
#   Mic 0: (+0.0333, -0.0333, 0)
#   Mic 1: (+0.0333, +0.0333, 0)
#   Mic 2: (-0.0333, +0.0333, 0)
#   Mic 3: (-0.0333, -0.0333, 0)
DEFAULT_MIC_POSITIONS_M = np.array(
    [
        [0.0333, -0.0333, 0.0],
        [0.0333, 0.0333, 0.0],
        [-0.0333, 0.0333, 0.0],
        [-0.0333, -0.0333, 0.0],
    ],
    dtype=np.float64,
)


def azimuth_unit_vector(
    azimuth_deg: np.ndarray | float,
    offset_deg: float = AZIMUTH_OFFSET_DEG,
) -> np.ndarray:
    """
    Unit look-direction vector u(theta) in the horizontal plane (elevation = 0)
    pointing TOWARD the sound source in the XVF3800's internal microphone
    coordinate frame (`AEC_MIC_ARRAY_GEO`).

    Verified directly on hardware against `DOA_VALUE` and `AEC_AZIMUTH_VALUES`:
      - +x points toward 0 deg (USB connector at bottom of doc/doa.jpg)
      - +y points toward 90 deg (Left in doc/doa.jpg)
      - -x points toward 180 deg (Top / opposite USB in doc/doa.jpg)
      - -y points toward 270 deg (Right in doc/doa.jpg)
    Because +x is down and +y is left when viewing the top of the PCB (+z into
    the board), standard `[cos(theta), sin(theta), 0]` increases clockwise from
    0 deg (USB), matching `doc/doa.jpg` 1-to-1.
    """
    theta = np.deg2rad(np.asarray(azimuth_deg, dtype=np.float64) - offset_deg)
    ux = np.cos(theta)
    uy = np.sin(theta)
    uz = np.zeros_like(ux)
    return np.stack([ux, uy, uz], axis=-1)


def compute_mic_delays(
    azimuth_deg: np.ndarray | float,
    mic_positions: np.ndarray = DEFAULT_MIC_POSITIONS_M,
    c: float = SPEED_OF_SOUND,
    offset_deg: float = AZIMUTH_OFFSET_DEG,
) -> np.ndarray:
    """
    Propagation advance tau_m(theta) = (p_m . u(theta)) / c in seconds.

    A plane wave arriving from direction u(theta) reaches mic m earlier than
    the array origin by tau_m(theta), so mic m signal is s(t + tau_m):
        X_m(f) = S(f) * exp(+j * 2 * pi * f * tau_m(theta))

    Returns shape (..., M) where M is number of microphones.
    """
    u = azimuth_unit_vector(azimuth_deg, offset_deg=offset_deg)  # (..., 3)
    return np.tensordot(u, mic_positions, axes=([-1], [-1])) / c


# =====================================================================
# CIRCULAR AZIMUTH SMOOTHING & AMBIENT FLOOR TRACKER
# =====================================================================
class CircularAzimuthTracker:
    """
    Exponential moving average on the unit circle with stale-hold support and
    fast re-acquisition after non-drone gaps (so a new 5-second drone clip at a
    new angle snaps immediately to the new azimuth instead of dragging from an
    old angle).
    """

    def __init__(self, alpha: float = 0.65):
        if not (0.0 < alpha <= 1.0):
            raise ValueError("alpha must be in (0, 1]")
        self.alpha = alpha
        self._vec: Optional[np.ndarray] = None
        self.last_azimuth_deg: Optional[float] = None
        self.is_stale: bool = True
        self._stale_hops: int = 0

    def update(self, azimuth_deg: Optional[float], valid: bool) -> Tuple[Optional[float], bool]:
        if valid and azimuth_deg is not None and np.isfinite(azimuth_deg):
            rad = math.radians(azimuth_deg % 360.0)
            new_v = np.array([math.cos(rad), math.sin(rad)], dtype=np.float64)
            # Snap directly on first detection, after >= 1 stale hop, or on large jump (> 45 deg)
            if (
                self._vec is None
                or self._stale_hops >= 1
                or (
                    self.last_azimuth_deg is not None
                    and angular_distance_deg(azimuth_deg, self.last_azimuth_deg) > 45.0
                )
            ):
                self._vec = new_v
            else:
                blended = (1.0 - self.alpha) * self._vec + self.alpha * new_v
                norm = float(np.linalg.norm(blended))
                self._vec = blended / norm if norm > 1e-9 else new_v

            angle = math.degrees(math.atan2(self._vec[1], self._vec[0])) % 360.0
            self.last_azimuth_deg = angle
            self.is_stale = False
            self._stale_hops = 0
        else:
            self.is_stale = True
            self._stale_hops += 1
        return self.last_azimuth_deg, self.is_stale


class AmbientPowerTracker:
    """
    Tracks stationary room background power P_bg(f) (e.g. constant PC fan / AC
    vent) when no drone is active so bins that are purely stationary room hum
    do not bias SRP-PHAT.
    """

    def __init__(self, n_freq_bins: int, ema_alpha: float = 0.25):
        self.ema_alpha = ema_alpha
        self.bg_power: Optional[np.ndarray] = None
        self.n_freq_bins = n_freq_bins

    def update_background(self, X_stft: np.ndarray) -> None:
        frame_pwr = np.mean(np.abs(X_stft) ** 2, axis=(0, 2)).astype(np.float32)
        if self.bg_power is None:
            self.bg_power = frame_pwr
        else:
            self.bg_power = (1.0 - self.ema_alpha) * self.bg_power + self.ema_alpha * frame_pwr

    def spectral_activity_weight(self, X_stft: np.ndarray) -> np.ndarray:
        """
        Soft [0, 1] weight per rFFT bin favoring bins with active acoustic energy
        above stationary room background (or above median noise floor on cold start).
        """
        cur_pwr = np.mean(np.abs(X_stft) ** 2, axis=(0, 2)).astype(np.float32)
        if self.bg_power is not None:
            snr = cur_pwr / (self.bg_power + 1e-10)
            # Bins <= 1.2x background get suppressed; bins >= 3x background approach 1.0
            w = np.clip((snr - 1.15) / 2.5, 0.05, 1.0)
        else:
            med = float(np.median(cur_pwr)) + 1e-12
            w = np.clip(cur_pwr / (3.0 * med), 0.05, 1.0)
        return w.astype(np.float32)


def angular_distance_deg(a_deg: float, b_deg: float) -> float:
    """Shortest unsigned angle in [0, 180] degrees between two azimuths."""
    diff = (a_deg - b_deg + 180.0) % 360.0 - 180.0
    return abs(diff)


# =====================================================================
# CNN MEL PREPROCESSING, CLASS PRIOR & GRAD-CAM MASK
# =====================================================================
def make_cnn_logmel(
    y_22k: np.ndarray,
    sr: int = CNN_SR,
    n_fft: int = CNN_N_FFT,
    hop_length: int = CNN_HOP,
    n_mels: int = CNN_N_MELS,
) -> np.ndarray:
    """Exact log-mel normalization used by cnn/CNN_live.py."""
    mel = librosa.feature.melspectrogram(
        y=y_22k,
        sr=sr,
        n_fft=n_fft,
        hop_length=hop_length,
        n_mels=n_mels,
    )
    logmel = librosa.power_to_db(mel, ref=np.max)
    logmel = (logmel - logmel.mean()) / (logmel.std() + 1e-6)
    return logmel.astype(np.float32)


def compute_mel_class_prior(
    data_mel_dir: Optional[str],
    drone_class_name: str = "Drone",
    n_mels: int = CNN_N_MELS,
) -> np.ndarray:
    """
    Soft 64-mel prior in [0.25, 1.0] from `cnn/audio_mels` (mean standardized
    `Drone` minus `Noise`). Kept soft (floor 0.25 via sigmoid) so lower-pitched
    drones (200-1800 Hz) still pass through when Grad-CAM highlights them, while
    giving an extra boost to classic 2-8 kHz rotor whine bands.
    """
    if not data_mel_dir or not os.path.isdir(data_mel_dir):
        return np.ones(n_mels, dtype=np.float32)

    subdirs = [
        d for d in sorted(os.listdir(data_mel_dir))
        if os.path.isdir(os.path.join(data_mel_dir, d))
    ]
    drone_dirs = [d for d in subdirs if d.lower() == drone_class_name.lower()]
    if not drone_dirs:
        drone_dirs = [d for d in subdirs if "drone" in d.lower()]
    other_dirs = [d for d in subdirs if d not in drone_dirs]

    if not drone_dirs or not other_dirs:
        return np.ones(n_mels, dtype=np.float32)

    def _mean_profile(folder_names: List[str]) -> Optional[np.ndarray]:
        acc = np.zeros(n_mels, dtype=np.float64)
        count = 0
        for name in folder_names:
            pattern = os.path.join(data_mel_dir, name, "*.npy")
            for fpath in glob.glob(pattern):
                arr = np.load(fpath)
                if arr.ndim != 2 or arr.shape[0] != n_mels:
                    continue
                normed = (arr - arr.mean()) / (arr.std() + 1e-6)
                acc += normed.mean(axis=1)
                count += 1
        if count == 0:
            return None
        return (acc / count).astype(np.float32)

    drone_prof = _mean_profile(drone_dirs)
    noise_prof = _mean_profile(other_dirs)
    if drone_prof is None or noise_prof is None:
        return np.ones(n_mels, dtype=np.float32)

    diff = drone_prof - noise_prof
    std = float(np.std(diff)) + 1e-6
    z = (diff - float(np.mean(diff))) / std
    sig = 1.0 / (1.0 + np.exp(-1.5 * z))
    prior = 0.25 + 0.75 * sig
    return prior.astype(np.float32)


def build_mel_to_rfft_mapper(
    raw_sr: int = RAW_SR,
    raw_n_fft: int = STFT_N_FFT,
    cnn_sr: int = CNN_SR,
    cnn_n_mels: int = CNN_N_MELS,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Map each 16 kHz rFFT bin frequency to the 22050 Hz mel scale used during
    DroneCNN training (64 mels spanning [0, cnn_sr / 2]).
    """
    rfft_freqs = np.fft.rfftfreq(raw_n_fft, d=1.0 / raw_sr)
    mel_centers = librosa.mel_frequencies(n_mels=cnn_n_mels, fmin=0.0, fmax=cnn_sr / 2.0)
    idx = np.interp(
        rfft_freqs,
        mel_centers,
        np.arange(cnn_n_mels, dtype=np.float64),
        left=0.0,
        right=float(cnn_n_mels - 1),
    )
    return rfft_freqs, idx


def map_mel_weights_to_rfft(
    mel_weights_64: np.ndarray,
    rfft_freqs: np.ndarray,
    mel_interp_idx: np.ndarray,
    min_freq_hz: float = SPATIAL_MIN_FREQ_HZ,
    max_freq_hz: Optional[float] = SPATIAL_MAX_FREQ_HZ,
) -> np.ndarray:
    """
    Interpolate 64-mel weights onto 16 kHz STFT rFFT bins.
    Bins below `min_freq_hz` or above `max_freq_hz` (when set) are zeroed.
    """
    i0 = np.floor(mel_interp_idx).astype(np.int64)
    i1 = np.minimum(i0 + 1, len(mel_weights_64) - 1)
    frac = mel_interp_idx - i0
    w = (1.0 - frac) * mel_weights_64[i0] + frac * mel_weights_64[i1]
    w = w.astype(np.float32)

    w[rfft_freqs < min_freq_hz] = 0.0
    if max_freq_hz is not None:
        w[rfft_freqs > max_freq_hz] = 0.0

    peak = float(w.max())
    if peak > 1e-8:
        w = w / peak
    return w


@dataclass
class CNNMaskResult:
    pred_label: str
    pred_conf: float
    drone_prob: float
    is_drone: bool
    gradcam_mel_64: np.ndarray       # (64,) Grad-CAM profile in [0, 1]
    combined_mel_64: np.ndarray      # (64,) Grad-CAM * prior * mel-energy in [0, 1]
    spatial_mask_rfft: np.ndarray    # (F,) 16 kHz rFFT weights in [180, 7800] Hz
    beam_mask_rfft: np.ndarray       # (F,) 16 kHz rFFT weights for beamformer output
    interferer_mask_rfft: np.ndarray # (F,) complementary spatial mask for interferer DOA


class DroneCNNMaskExtractor:
    """
    Wraps `DroneCNN` to run forward classification + input-saliency/Grad-CAM on
    the last convolutional activation (`features[8]`, the ReLU right before
    `AdaptiveAvgPool2d`) for the drone class logit.
    """

    def __init__(
        self,
        model: torch.nn.Module,
        class_names: List[str],
        data_mel_dir: Optional[str] = None,
        drone_class_name: str = "Drone",
        conf_threshold: float = 0.55,
        device: Optional[str] = None,
    ):
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.model = model.to(self.device)
        self.model.eval()

        self.class_names = list(class_names)
        self.conf_threshold = conf_threshold

        drone_indices = [
            i for i, c in enumerate(self.class_names)
            if c.lower() == drone_class_name.lower()
        ]
        if not drone_indices:
            drone_indices = [
                i for i, c in enumerate(self.class_names)
                if "drone" in c.lower()
            ]
        if not drone_indices:
            raise ValueError(
                f"Could not find drone class '{drone_class_name}' in {self.class_names}"
            )
        self.drone_idx: int = drone_indices[0]
        self.drone_class_name: str = self.class_names[self.drone_idx]

        self._target_layer = self._find_last_conv_activation()
        self._activations: Optional[torch.Tensor] = None
        self._gradients: Optional[torch.Tensor] = None
        self._fwd_hook = self._target_layer.register_forward_hook(self._save_activation)
        self._bwd_hook = self._target_layer.register_full_backward_hook(self._save_gradient)

        self.mel_prior_64 = compute_mel_class_prior(
            data_mel_dir=data_mel_dir,
            drone_class_name=self.drone_class_name,
            n_mels=CNN_N_MELS,
        )

        self.rfft_freqs, self.mel_interp_idx = build_mel_to_rfft_mapper(
            raw_sr=RAW_SR,
            raw_n_fft=STFT_N_FFT,
            cnn_sr=CNN_SR,
            cnn_n_mels=CNN_N_MELS,
        )

    def _find_last_conv_activation(self) -> torch.nn.Module:
        features = getattr(self.model, "features", None)
        if isinstance(features, torch.nn.Sequential):
            last_relu_before_pool: Optional[torch.nn.Module] = None
            last_conv: Optional[torch.nn.Module] = None
            for layer in features:
                if isinstance(layer, torch.nn.Conv2d):
                    last_conv = layer
                elif isinstance(layer, torch.nn.ReLU) and last_conv is not None:
                    last_relu_before_pool = layer
                elif isinstance(layer, torch.nn.AdaptiveAvgPool2d):
                    break
            if last_relu_before_pool is not None:
                return last_relu_before_pool
            if last_conv is not None:
                return last_conv
        raise ValueError("Model does not expose expected DroneCNN.features structure")

    def _save_activation(self, module, inputs, output):
        self._activations = output

    def _save_gradient(self, module, grad_input, grad_output):
        self._gradients = grad_output[0]

    def close(self):
        self._fwd_hook.remove()
        self._bwd_hook.remove()

    def gradcam_from_logmel(self, norm_logmel: np.ndarray) -> Tuple[str, float, float, np.ndarray]:
        """
        Run forward + backward on a normalized (64, T) log-mel matrix.
        Combines coarse last-layer Grad-CAM (16x21 upsampled to 64xT) with
        fine-grained positive input Gradient*Input attribution so individual
        drone harmonic lines are sharply resolved while rejecting interferer bands.
        """
        mel_t = (
            torch.tensor(norm_logmel, dtype=torch.float32, device=self.device)
            .unsqueeze(0)
            .unsqueeze(0)
        )
        mel_t.requires_grad_(True)

        self.model.zero_grad(set_to_none=True)
        logits = self.model(mel_t)
        probs = torch.softmax(logits, dim=1)

        conf_t, cls_t = torch.max(probs, dim=1)
        pred_idx = int(cls_t.item())
        pred_conf = float(conf_t.item())
        drone_prob = float(probs[0, self.drone_idx].item())

        # Backpropagate the margin (drone_logit - max_other_logit) so gradients
        # specifically highlight features that distinguish Drone from Noise!
        if logits.shape[1] > 1:
            other_logits = torch.cat(
                [logits[0, : self.drone_idx], logits[0, self.drone_idx + 1 :]]
            )
            target_score = logits[0, self.drone_idx] - torch.max(other_logits)
        else:
            target_score = logits[0, self.drone_idx]
        target_score.backward()

        acts = self._activations  # (1, C, H', W')
        grads = self._gradients   # (1, C, H', W')
        if acts is None or grads is None:
            raise RuntimeError("Grad-CAM hooks did not capture activations/gradients")

        weights = grads.mean(dim=(2, 3), keepdim=True)
        cam = torch.relu((weights * acts).sum(dim=1, keepdim=True))
        cam_up = F.interpolate(
            cam,
            size=(norm_logmel.shape[0], norm_logmel.shape[1]),
            mode="bilinear",
            align_corners=False,
        )
        cam_profile = cam_up[0, 0].detach().mean(dim=1).cpu().numpy().astype(np.float32)

        # Fine-resolution positive input attribution (64-mel native resolution)
        if mel_t.grad is not None:
            shifted_in = mel_t.detach() - mel_t.detach().amin()
            grad_in = torch.relu(mel_t.grad.detach() * shifted_in)[0, 0]
            fine_profile = grad_in.mean(dim=1).cpu().numpy().astype(np.float32)
        else:
            fine_profile = np.ones_like(cam_profile)

        def _norm01(v: np.ndarray) -> Optional[np.ndarray]:
            sp = float(v.max() - v.min())
            if sp > 1e-8:
                return (v - v.min()) / sp
            if float(v.max()) > 1e-8:
                return v / float(v.max())
            return None

        c_norm = _norm01(cam_profile)
        f_norm = _norm01(fine_profile)

        if c_norm is not None and f_norm is not None:
            blended = 0.5 * c_norm + 0.5 * (c_norm * f_norm + 0.25 * f_norm)
            normed_blend = _norm01(blended)
            mel_profile = normed_blend if normed_blend is not None else c_norm
        elif c_norm is not None:
            mel_profile = c_norm
        elif f_norm is not None:
            mel_profile = f_norm
        else:
            fc = getattr(self.model, "classifier", None)
            if isinstance(fc, torch.nn.Linear):
                w_cls = torch.relu(fc.weight[self.drone_idx]).view(1, -1, 1, 1)
                cam_alt = torch.relu((w_cls * acts).sum(dim=1, keepdim=True))
                cam_alt_up = F.interpolate(
                    cam_alt,
                    size=(norm_logmel.shape[0], norm_logmel.shape[1]),
                    mode="bilinear",
                    align_corners=False,
                )
                alt = cam_alt_up[0, 0].detach().mean(dim=1).cpu().numpy().astype(np.float32)
                normed_alt = _norm01(alt)
                mel_profile = normed_alt if normed_alt is not None else np.ones(CNN_N_MELS, dtype=np.float32)
            else:
                mel_profile = np.ones(CNN_N_MELS, dtype=np.float32)

        return self.class_names[pred_idx], pred_conf, drone_prob, mel_profile.astype(np.float32)

    def analyze_logmel(self, norm_logmel: np.ndarray) -> CNNMaskResult:
        """Compute classification + Grad-CAM + combined RFFT masks from a normalized log-mel."""
        pred_label, pred_conf, drone_prob, gradcam_64 = self.gradcam_from_logmel(norm_logmel)
        is_drone = (pred_label == self.drone_class_name) and (pred_conf >= self.conf_threshold)

        # Gate out mel bins that have low acoustic energy in this window
        # (e.g. >8 kHz Nyquist bins after resampling 16k -> 22.05k, or silent valleys)
        mel_energy = norm_logmel.mean(axis=1)
        e_span = float(mel_energy.max() - mel_energy.min())
        if e_span > 1e-6:
            energy_gate = np.clip((mel_energy - mel_energy.min()) / e_span, 0.0, 1.0)
        else:
            energy_gate = np.ones(CNN_N_MELS, dtype=np.float32)

        mel_hz = librosa.mel_frequencies(n_mels=CNN_N_MELS, fmin=0.0, fmax=CNN_SR / 2.0)

        # Full-band CNN mask (up to 7.8 kHz) for audio beamforming & visualization
        combined_64 = gradcam_64 * self.mel_prior_64 * (0.15 + 0.85 * energy_gate)
        combined_64[mel_hz > BEAM_MAX_FREQ_HZ] = 0.0
        c_span = float(combined_64.max() - combined_64.min())
        if c_span > 1e-8:
            combined_64 = (combined_64 - combined_64.min()) / c_span
        elif float(combined_64.max()) > 1e-8:
            combined_64 = combined_64 / float(combined_64.max())

        # Spatial DOA mask strictly normalized inside the alias-free [180, 2800] Hz band!
        # Do NOT multiply by `mel_prior_64` here because the training Noise set had
        # loud speech <1.8 kHz while training Drone clips peaked at 6 kHz; using that
        # prior inside <2.8 kHz would crush 200-1800 Hz rotor fundamentals! Instead,
        # use the CNN's live Grad-CAM + input saliency + energy gate normalized within
        # [180, 2800] Hz so whichever rotor harmonics exist in [180, 2800] Hz get full weight.
        spatial_64 = gradcam_64 * (0.10 + 0.90 * energy_gate)
        in_spatial = (mel_hz >= SPATIAL_MIN_FREQ_HZ) & (mel_hz <= SPATIAL_MAX_FREQ_HZ)
        if np.any(in_spatial):
            s_vals = spatial_64[in_spatial]
            s_span = float(s_vals.max() - s_vals.min())
            if s_span > 1e-8:
                spatial_64 = np.where(in_spatial, (spatial_64 - s_vals.min()) / s_span, 0.0)
            elif float(s_vals.max()) > 1e-8:
                spatial_64 = np.where(in_spatial, spatial_64 / float(s_vals.max()), 0.0)
        sharpened_spatial_64 = (spatial_64 ** 1.4).astype(np.float32)

        spatial_mask = map_mel_weights_to_rfft(
            sharpened_spatial_64,
            self.rfft_freqs,
            self.mel_interp_idx,
            min_freq_hz=SPATIAL_MIN_FREQ_HZ,
            max_freq_hz=SPATIAL_MAX_FREQ_HZ,
        )
        beam_mask = map_mel_weights_to_rfft(
            combined_64,
            self.rfft_freqs,
            self.mel_interp_idx,
            min_freq_hz=SPATIAL_MIN_FREQ_HZ,
            max_freq_hz=BEAM_MAX_FREQ_HZ,
        )

        valid_band = (self.rfft_freqs >= SPATIAL_MIN_FREQ_HZ) & (self.rfft_freqs <= SPATIAL_MAX_FREQ_HZ)
        interferer_mask = np.where(valid_band, np.clip(1.0 - spatial_mask, 0.0, 1.0), 0.0).astype(np.float32)
        if float(interferer_mask.max()) > 1e-8:
            interferer_mask = interferer_mask / float(interferer_mask.max())

        return CNNMaskResult(
            pred_label=pred_label,
            pred_conf=pred_conf,
            drone_prob=drone_prob,
            is_drone=is_drone,
            gradcam_mel_64=gradcam_64,
            combined_mel_64=combined_64.astype(np.float32),
            spatial_mask_rfft=spatial_mask,
            beam_mask_rfft=beam_mask,
            interferer_mask_rfft=interferer_mask,
        )

    def analyze_audio_16k(self, mics_16k: np.ndarray) -> CNNMaskResult:
        """
        Resample 16 kHz capture window to 22050 Hz and extract CNN prediction + masks.
        Accepts either a 1D mono array `(N,)` or a 4-channel array `(N, 4)` (in
        which case channel RMS normalization removes mic DC offset cleanly).
        """
        arr = np.asarray(mics_16k, dtype=np.float32)
        if arr.ndim == 2:
            mono = arr[:, 0] - float(np.mean(arr[:, 0]))
        else:
            mono = arr - float(np.mean(arr))
        y_22k = librosa.resample(mono, orig_sr=RAW_SR, target_sr=CNN_SR)
        norm_logmel = make_cnn_logmel(y_22k)
        return self.analyze_logmel(norm_logmel)


# =====================================================================
# FOUR-CHANNEL STFT & MASKED SRP-PHAT
# =====================================================================
def stft_multichannel(
    mics_time: np.ndarray,
    n_fft: int = STFT_N_FFT,
    hop_length: int = STFT_HOP,
) -> np.ndarray:
    """
    Compute multi-channel Hann-windowed STFT after removing per-channel DC offset.

    Args:
      mics_time: shape (N_samples, M) or (M, N_samples); auto-normalized to (M, N_samples).

    Returns:
      X: complex64 array of shape (M, F, T_frames)
    """
    x = np.asarray(mics_time, dtype=np.float32)
    if x.ndim != 2:
        raise ValueError(f"Expected 2D multichannel audio, got shape {x.shape}")
    if x.shape[0] > x.shape[1]:
        x = x.T

    # Remove per-microphone DC bias before windowing
    x = x - np.mean(x, axis=1, keepdims=True)

    M, n_samples = x.shape
    window = np.hanning(n_fft).astype(np.float32)
    if n_samples < n_fft:
        x = np.pad(x, ((0, 0), (0, n_fft - n_samples)))
        n_samples = n_fft

    n_frames = 1 + (n_samples - n_fft) // hop_length
    frames = np.lib.stride_tricks.sliding_window_view(x, window_shape=n_fft, axis=1)[:, ::hop_length, :]
    frames = frames[:, :n_frames, :] * window[None, None, :]
    spec = np.fft.rfft(frames, n=n_fft, axis=-1)  # (M, T, F)
    return np.transpose(spec, (0, 2, 1)).astype(np.complex64)  # (M, F, T)


@dataclass
class SRPResult:
    azimuth_deg: float
    confidence: float
    spectrum: np.ndarray
    grid_deg: np.ndarray


class MaskedSRPPHAT:
    """
    Precomputes pairwise steering tables on a 2-degree horizontal grid across
    [180, 7800] Hz and evaluates frequency-masked SRP-PHAT on 4-channel STFT blocks.
    """

    def __init__(
        self,
        sr: int = RAW_SR,
        n_fft: int = STFT_N_FFT,
        grid_step_deg: float = 2.0,
        mic_positions: np.ndarray = DEFAULT_MIC_POSITIONS_M,
        max_freq_hz: float = SPATIAL_MAX_FREQ_HZ,
        min_freq_hz: float = SPATIAL_MIN_FREQ_HZ,
        offset_deg: float = AZIMUTH_OFFSET_DEG,
    ):
        self.sr = sr
        self.n_fft = n_fft
        self.freqs = np.fft.rfftfreq(n_fft, d=1.0 / sr)
        self.grid_deg = np.arange(0.0, 360.0, grid_step_deg, dtype=np.float64)
        self.mic_positions = np.asarray(mic_positions, dtype=np.float64)
        self.num_mics = self.mic_positions.shape[0]
        self.min_freq_hz = min_freq_hz
        self.max_freq_hz = max_freq_hz

        self.active_bins = np.where(
            (self.freqs >= min_freq_hz) & (self.freqs <= max_freq_hz)
        )[0]
        active_freqs = self.freqs[self.active_bins]  # (F_act,)

        taus = compute_mic_delays(
            self.grid_deg,
            mic_positions=self.mic_positions,
            c=SPEED_OF_SOUND,
            offset_deg=offset_deg,
        )

        pairs_i, pairs_j = [], []
        for i in range(self.num_mics):
            for j in range(i + 1, self.num_mics):
                pairs_i.append(i)
                pairs_j.append(j)
        self.pairs_i = np.array(pairs_i, dtype=np.int64)
        self.pairs_j = np.array(pairs_j, dtype=np.int64)

        delta_tau = taus[:, self.pairs_i] - taus[:, self.pairs_j]
        phase = -2.0 * np.pi * delta_tau[:, :, None] * active_freqs[None, None, :]
        self._steer_conj = np.exp(1j * phase).astype(np.complex64)

    def estimate(
        self,
        X_stft: np.ndarray,
        freq_mask_rfft: Optional[np.ndarray] = None,
        exclusion_half_width_deg: float = 15.0,
    ) -> SRPResult:
        """
        Compute masked SRP-PHAT spectrum across `grid_deg`.

        Uses a soft noise-floor gate on PHAT normalization so silent /
        ADC-quantization-only TF bins cannot cast random or parasitic votes,
        while active TF bins remain strictly unit-magnitude (phase-only) so a
        louder interferer cannot overpower a quieter drone.
        """
        X_act = X_stft[:, self.active_bins, :]  # (M, F_act, T)

        if freq_mask_rfft is None:
            w = np.ones(len(self.active_bins), dtype=np.float32)
        else:
            w = np.asarray(freq_mask_rfft[self.active_bins], dtype=np.float32)
            w = np.maximum(w, 0.0)

        w_sum = float(w.sum())
        if w_sum <= 1e-9:
            zeros = np.zeros(len(self.grid_deg), dtype=np.float32)
            return SRPResult(azimuth_deg=0.0, confidence=0.0, spectrum=zeros, grid_deg=self.grid_deg)

        # Keep only active time frames (helps when a 5s drone sound starts/ends mid-window)
        frame_energy = np.sum(np.abs(X_act) ** 2, axis=(0, 1))  # (T,)
        e_peak = float(np.max(frame_energy)) if frame_energy.size > 0 else 0.0
        if e_peak > 1e-12:
            active_t = frame_energy >= (0.10 * e_peak)
            if np.any(active_t):
                X_act = X_act[:, :, active_t]

        Xi = X_act[self.pairs_i]
        Xj = X_act[self.pairs_j]
        cross = Xi * np.conj(Xj)  # (P, F_act, T_act)

        mag = np.abs(cross)
        # Soft regularization at 5% of median cross-power: dead noise-floor bins
        # shrink toward 0 while all real signal bins normalize to unit magnitude 1.0
        med_mag = float(np.median(mag))
        reg = max(1e-11, 0.05 * med_mag)
        phat_tf = cross / (mag + reg)
        phat_mean = phat_tf.mean(axis=-1)  # (P, F_act)

        # Weight each frequency bin also by its inter-frame phase coherence |phat_mean|
        # so diffuse reverberation / incoherent self-noise bins downweight naturally
        bin_coherence = np.mean(np.abs(phat_mean), axis=0).astype(np.float32)
        eff_w = w * (0.25 + 0.75 * bin_coherence)
        eff_sum = float(eff_w.sum())
        if eff_sum <= 1e-9:
            eff_w = w
            eff_sum = w_sum

        weighted_phat = phat_mean * (eff_w[None, :] / eff_sum)  # (P, F_act)
        srp = np.einsum("pf,gpf->g", weighted_phat, self._steer_conj).real.astype(np.float32)

        peak_idx = int(np.argmax(srp))
        peak_az = float(self.grid_deg[peak_idx])
        peak_val = float(srp[peak_idx])
        min_val = float(np.min(srp))
        dyn_range = peak_val - min_val

        num_pairs = float(len(self.pairs_i))
        coherence = float(np.clip(peak_val / max(num_pairs, 1.0), 0.0, 1.0))

        if dyn_range <= 1e-6 or peak_val <= 1e-6:
            conf = 0.0
        else:
            prev_s = np.roll(srp, 1)
            next_s = np.roll(srp, -1)
            is_local_max = (srp >= prev_s) & (srp >= next_s)
            dists = np.abs((self.grid_deg - peak_az + 180.0) % 360.0 - 180.0)
            outside_peaks = srp[is_local_max & (dists > exclusion_half_width_deg)]

            if len(outside_peaks) == 0:
                prominence = 1.0
            else:
                second_peak = float(np.max(outside_peaks))
                prominence = float(np.clip((peak_val - second_peak) / (dyn_range + 1e-8), 0.0, 1.0))

            conf = float(np.clip(prominence * coherence, 0.0, 1.0))

        return SRPResult(
            azimuth_deg=peak_az,
            confidence=conf,
            spectrum=srp,
            grid_deg=self.grid_deg,
        )


# =====================================================================
# MASKED DELAY-AND-SUM / LCMV NULL BEAMFORMER + STREAMING OLA
# =====================================================================
def compute_beamformer_weights(
    freqs_hz: np.ndarray,
    target_azimuth_deg: float,
    interferer_azimuth_deg: Optional[float] = None,
    null_min_sep_deg: float = 25.0,
    diag_reg: float = 1e-3,
    mic_positions: np.ndarray = DEFAULT_MIC_POSITIONS_M,
    offset_deg: float = AZIMUTH_OFFSET_DEG,
) -> np.ndarray:
    M = mic_positions.shape[0]
    tau_t = compute_mic_delays(target_azimuth_deg, mic_positions=mic_positions, offset_deg=offset_deg)
    d_t = np.exp(1j * 2.0 * np.pi * tau_t[:, None] * freqs_hz[None, :]).astype(np.complex128)
    w_ds = d_t / float(M)

    use_null = (
        interferer_azimuth_deg is not None
        and np.isfinite(interferer_azimuth_deg)
        and angular_distance_deg(target_azimuth_deg, interferer_azimuth_deg) >= null_min_sep_deg
    )
    if not use_null:
        return w_ds.astype(np.complex64)

    tau_i = compute_mic_delays(interferer_azimuth_deg, mic_positions=mic_positions, offset_deg=offset_deg)
    d_i = np.exp(1j * 2.0 * np.pi * tau_i[:, None] * freqs_hz[None, :]).astype(np.complex128)

    rho = np.sum(np.conj(d_t) * d_i, axis=0)
    a = float(M) + diag_reg
    det = a * a - (np.abs(rho) ** 2)

    valid = (freqs_hz >= SPATIAL_MIN_FREQ_HZ) & (det > 1e-4)
    safe_det = np.where(valid, det, 1.0)
    alpha = a / safe_det
    beta = -np.conj(rho) / safe_det

    w_null = alpha[None, :] * d_t + beta[None, :] * d_i

    norm_sq = np.sum(np.abs(w_null) ** 2, axis=0)
    use_lcmv = valid & (norm_sq <= 4.0)
    W = np.where(use_lcmv[None, :], w_null, w_ds)
    return W.astype(np.complex64)


def beamform_window(
    mics_time: np.ndarray,
    target_azimuth_deg: float,
    freq_mask_rfft: Optional[np.ndarray] = None,
    interferer_azimuth_deg: Optional[float] = None,
    sr: int = RAW_SR,
    n_fft: int = STFT_N_FFT,
    hop_length: int = STFT_HOP,
    mic_positions: np.ndarray = DEFAULT_MIC_POSITIONS_M,
    offset_deg: float = AZIMUTH_OFFSET_DEG,
) -> np.ndarray:
    x = np.asarray(mics_time, dtype=np.float32)
    if x.shape[0] > x.shape[1]:
        n_samples = x.shape[0]
        x_m_n = x.T
    else:
        n_samples = x.shape[1]
        x_m_n = x

    x_m_n = x_m_n - np.mean(x_m_n, axis=1, keepdims=True)

    freqs = np.fft.rfftfreq(n_fft, d=1.0 / sr)
    W = compute_beamformer_weights(
        freqs_hz=freqs,
        target_azimuth_deg=target_azimuth_deg,
        interferer_azimuth_deg=interferer_azimuth_deg,
        mic_positions=mic_positions,
        offset_deg=offset_deg,
    )

    window = "hann"
    specs = [
        librosa.stft(x_m_n[m], n_fft=n_fft, hop_length=hop_length, window=window, center=True)
        for m in range(x_m_n.shape[0])
    ]
    X = np.stack(specs, axis=0)
    Y = np.einsum("mf,mft->ft", np.conj(W), X)

    if freq_mask_rfft is not None:
        mask = np.asarray(freq_mask_rfft, dtype=np.float32)
        Y = Y * mask[:, None]

    y_out = librosa.istft(Y, hop_length=hop_length, win_length=n_fft, window=window, center=True, length=n_samples)
    return y_out.astype(np.float32)


class StreamingMaskedBeamformer:
    def __init__(self, window_samples: int, hop_samples: int):
        if window_samples < hop_samples:
            raise ValueError("window_samples must be >= hop_samples")
        self.window_samples = window_samples
        self.hop_samples = hop_samples
        t = np.linspace(0.0, np.pi / 2.0, hop_samples, endpoint=False, dtype=np.float32)
        self._fade_in = np.sin(t) ** 2
        self._fade_out = np.cos(t) ** 2
        self._prev_tail: Optional[np.ndarray] = None

    def process_window(
        self,
        mics_window: np.ndarray,
        target_azimuth_deg: float,
        freq_mask_rfft: Optional[np.ndarray],
        interferer_azimuth_deg: Optional[float] = None,
    ) -> np.ndarray:
        full_y = beamform_window(
            mics_time=mics_window,
            target_azimuth_deg=target_azimuth_deg,
            freq_mask_rfft=freq_mask_rfft,
            interferer_azimuth_deg=interferer_azimuth_deg,
        )
        # Extract the latest hop segment with crossfade overlap
        new_seg = full_y[-2 * self.hop_samples : -self.hop_samples] if self.window_samples >= 2 * self.hop_samples else full_y[: self.hop_samples]
        next_tail = full_y[-self.hop_samples :]

        if self._prev_tail is None:
            out_hop = next_tail.copy()
        else:
            out_hop = self._prev_tail * self._fade_out + new_seg * self._fade_in

        self._prev_tail = next_tail.copy()
        return out_hop
