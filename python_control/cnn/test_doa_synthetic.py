"""
Offline synthetic verification for CNN-guided drone DOA & beamforming
(no ReSpeaker hardware required).

Checks:
1. Four-channel plane-wave scene with a quieter harmonic drone stack at a known
   azimuth (e.g. 55 deg) and a much louder (+15 dB) broadband/band-limited
   interferer at a separate azimuth (e.g. 210 deg):
     - Unmasked (all-ones) SRP-PHAT is pulled toward the louder interferer.
     - Frequency-masked SRP-PHAT lands within 10 deg of the true drone azimuth.
     - Complementary interferer pass recovers the interferer azimuth within 10 deg.
     - Masked LCMV beamformer suppresses the interferer relative to raw mic 0.
2. Saved `Drone` log-mel from `cnn/audio_mels/Drone` passed through `DroneCNN`
   Grad-CAM + class-prior extractor produces finite, non-flat frequency weights.
"""

from __future__ import annotations

import glob
import os
import sys
import unittest

import numpy as np
import torch

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from scripts.Full_training_pipeline import DroneCNN
from scripts.drone_doa import (
    DEFAULT_MIC_POSITIONS_M,
    DroneCNNMaskExtractor,
    MaskedSRPPHAT,
    RAW_SR,
    SPATIAL_MAX_FREQ_HZ,
    SPATIAL_MIN_FREQ_HZ,
    STFT_N_FFT,
    angular_distance_deg,
    beamform_window,
    compute_mic_delays,
    stft_multichannel,
)


def synthesize_plane_wave(
    mono_sig: np.ndarray,
    azimuth_deg: float,
    sr: int = RAW_SR,
    mic_positions: np.ndarray = DEFAULT_MIC_POSITIONS_M,
) -> np.ndarray:
    """
    Apply exact fractional-sample plane-wave time advances tau_m(theta) in the
    frequency domain to generate a 4-channel recording of shape (N, 4).
    """
    n = len(mono_sig)
    spec = np.fft.rfft(mono_sig, n=n)
    freqs = np.fft.rfftfreq(n, d=1.0 / sr)
    taus = compute_mic_delays(azimuth_deg, mic_positions=mic_positions)  # (4,)
    # x_m(t) = s(t + tau_m)  <->  X_m(f) = S(f) * exp(+j * 2 * pi * f * tau_m)
    shifted_specs = spec[None, :] * np.exp(1j * 2.0 * np.pi * taus[:, None] * freqs[None, :])
    mics = np.fft.irfft(shifted_specs, n=n, axis=-1).T  # (N, 4)
    return mics.astype(np.float32)


class TestDroneDOASynthetic(unittest.TestCase):
    def test_masked_srp_phat_beats_louder_interferer(self):
        rng = np.random.default_rng(42)
        sr = RAW_SR
        duration_s = 1.0
        n_samples = int(sr * duration_s)
        t = np.arange(n_samples, dtype=np.float64) / sr

        true_drone_az = 58.0
        true_interf_az = 214.0

        # Quieter drone: rotor harmonic stack at 180, 360, 540, 720, 900 Hz (RMS ~ 0.05)
        drone_harmonics_hz = [180.0, 360.0, 540.0, 720.0, 900.0]
        drone_mono = np.zeros(n_samples, dtype=np.float64)
        for k, f0 in enumerate(drone_harmonics_hz, start=1):
            phase = rng.uniform(0.0, 2.0 * np.pi)
            drone_mono += (1.0 / (0.7 + 0.3 * k)) * np.sin(2.0 * np.pi * f0 * t + phase)
        drone_mono = 0.05 * (drone_mono / (np.std(drone_mono) + 1e-12))

        # Much louder interferer (+16 dB louder in RMS, occupying 1150..2350 Hz across many bins)
        white = rng.standard_normal(n_samples)
        W_spec = np.fft.rfft(white)
        w_freqs = np.fft.rfftfreq(n_samples, d=1.0 / sr)
        interf_band = (w_freqs >= 1150.0) & (w_freqs <= 2350.0)
        W_spec[~interf_band] = 0.0
        interf_mono = np.fft.irfft(W_spec, n=n_samples)
        interf_mono = 0.32 * (interf_mono / (np.std(interf_mono) + 1e-12))

        # Verify interferer really is the loudest source in the room
        self.assertGreater(np.std(interf_mono), 5.0 * np.std(drone_mono))

        drone_4ch = synthesize_plane_wave(drone_mono, true_drone_az, sr=sr)
        interf_4ch = synthesize_plane_wave(interf_mono, true_interf_az, sr=sr)
        sensor_noise = 0.002 * rng.standard_normal(drone_4ch.shape).astype(np.float32)
        mix_4ch = drone_4ch + interf_4ch + sensor_noise

        X_stft = stft_multichannel(mix_4ch)
        srp = MaskedSRPPHAT(sr=sr)

        # 1) All-ones mask: PHAT sums equally over bins; interferer occupies far more bins
        #    (1150-2350 Hz) than the 5 harmonic lines, so unmasked SRP-PHAT points to interferer.
        rfft_freqs = np.fft.rfftfreq(STFT_N_FFT, d=1.0 / sr)
        ones_mask = np.where(
            (rfft_freqs >= SPATIAL_MIN_FREQ_HZ) & (rfft_freqs <= SPATIAL_MAX_FREQ_HZ),
            1.0,
            0.0,
        ).astype(np.float32)
        unmasked_res = srp.estimate(X_stft, freq_mask_rfft=ones_mask)
        err_unmasked_to_interf = angular_distance_deg(unmasked_res.azimuth_deg, true_interf_az)
        err_unmasked_to_drone = angular_distance_deg(unmasked_res.azimuth_deg, true_drone_az)
        self.assertLess(
            err_unmasked_to_interf,
            err_unmasked_to_drone,
            msg=(
                f"Expected unmasked SRP-PHAT ({unmasked_res.azimuth_deg:.1f} deg) to land nearer "
                f"interferer ({true_interf_az} deg) than drone ({true_drone_az} deg)"
            ),
        )

        # 2) Drone frequency mask selecting the harmonic comb -> must lock onto quieter drone within 10 deg
        drone_mask = np.zeros_like(rfft_freqs, dtype=np.float32)
        for f0 in drone_harmonics_hz:
            drone_mask += np.exp(-0.5 * ((rfft_freqs - f0) / 18.0) ** 2).astype(np.float32)
        drone_mask[rfft_freqs > SPATIAL_MAX_FREQ_HZ] = 0.0
        drone_mask /= float(drone_mask.max())

        masked_res = srp.estimate(X_stft, freq_mask_rfft=drone_mask)
        drone_err = angular_distance_deg(masked_res.azimuth_deg, true_drone_az)
        self.assertLessEqual(
            drone_err,
            10.0,
            msg=f"Masked SRP-PHAT azimuth {masked_res.azimuth_deg:.1f} deg exceeded 10 deg from {true_drone_az} deg",
        )

        # 3) Complementary mask recovers interferer azimuth within 10 deg
        comp_mask = np.where(
            (rfft_freqs >= SPATIAL_MIN_FREQ_HZ) & (rfft_freqs <= SPATIAL_MAX_FREQ_HZ),
            np.clip(1.0 - drone_mask, 0.0, 1.0),
            0.0,
        ).astype(np.float32)
        interf_res = srp.estimate(X_stft, freq_mask_rfft=comp_mask)
        interf_err = angular_distance_deg(interf_res.azimuth_deg, true_interf_az)
        self.assertLessEqual(
            interf_err,
            10.0,
            msg=f"Complementary SRP-PHAT azimuth {interf_res.azimuth_deg:.1f} deg exceeded 10 deg from {true_interf_az} deg",
        )

        # 4) Masked beamformer output suppresses the louder interferer dramatically
        y_beam = beamform_window(
            mics_time=mix_4ch,
            target_azimuth_deg=masked_res.azimuth_deg,
            freq_mask_rfft=drone_mask,
            interferer_azimuth_deg=interf_res.azimuth_deg,
            sr=sr,
        )
        # Measure SIR improvement: project output onto drone vs interferer bands
        Y_spec = np.abs(np.fft.rfft(y_beam))
        M0_spec = np.abs(np.fft.rfft(mix_4ch[:, 0]))
        out_freqs = np.fft.rfftfreq(len(y_beam), d=1.0 / sr)
        in_interf = (out_freqs >= 1150.0) & (out_freqs <= 2350.0)
        in_drone = np.zeros_like(in_interf)
        for f0 in drone_harmonics_hz:
            in_drone |= np.abs(out_freqs - f0) <= 20.0

        raw_sir = np.sum(M0_spec[in_drone] ** 2) / (np.sum(M0_spec[in_interf] ** 2) + 1e-12)
        beam_sir = np.sum(Y_spec[in_drone] ** 2) / (np.sum(Y_spec[in_interf] ** 2) + 1e-12)
        self.assertGreater(beam_sir, raw_sir * 100.0)

        print(
            f"[Synthetic DOA] True drone={true_drone_az:.1f} deg | "
            f"Unmasked={unmasked_res.azimuth_deg:.1f} deg | "
            f"Masked={masked_res.azimuth_deg:.1f} deg (err={drone_err:.1f} deg, conf={masked_res.confidence:.2f}) | "
            f"Interferer={interf_res.azimuth_deg:.1f} deg"
        )

    def test_gradcam_on_saved_drone_mel(self):
        model_path = os.path.join(THIS_DIR, "drone_cnn_4class.pth")
        mel_dir = os.path.join(THIS_DIR, "audio_mels")
        drone_mels = sorted(glob.glob(os.path.join(mel_dir, "Drone", "*.npy")))

        self.assertTrue(os.path.isfile(model_path), f"Missing model checkpoint: {model_path}")
        self.assertGreater(len(drone_mels), 0, f"No saved Drone .npy mels found under {mel_dir}")

        ckpt = torch.load(model_path, map_location="cpu")
        class_names = list(ckpt.get("class_names", ["Drone", "Noise"]))
        model = DroneCNN(len(class_names))
        model.load_state_dict(ckpt["model_state_dict"])

        extractor = DroneCNNMaskExtractor(
            model=model,
            class_names=class_names,
            data_mel_dir=mel_dir,
            drone_class_name="Drone",
            device="cpu",
        )
        try:
            # Find a saved Drone mel classified with high confidence (check first few clips)
            chosen_res = None
            for mel_path in drone_mels[:10]:
                raw_mel = np.load(mel_path)
                norm_mel = ((raw_mel - raw_mel.mean()) / (raw_mel.std() + 1e-6)).astype(np.float32)
                res = extractor.analyze_logmel(norm_mel)
                if res.is_drone:
                    chosen_res = res
                    break
            if chosen_res is None:
                raw_mel = np.load(drone_mels[0])
                norm_mel = ((raw_mel - raw_mel.mean()) / (raw_mel.std() + 1e-6)).astype(np.float32)
                chosen_res = extractor.analyze_logmel(norm_mel)

            # Assert finite and non-flat weights for Grad-CAM, combined 64-mel, and 16k rFFT spatial mask
            for name, arr in (
                ("gradcam_mel_64", chosen_res.gradcam_mel_64),
                ("combined_mel_64", chosen_res.combined_mel_64),
                ("spatial_mask_rfft", chosen_res.spatial_mask_rfft),
            ):
                self.assertTrue(np.all(np.isfinite(arr)), f"{name} contains non-finite values")
                self.assertGreater(
                    float(np.std(arr)),
                    1e-3,
                    f"{name} is unexpectedly flat (std={np.std(arr):.6f})",
                )

            # Spatial mask must strictly zero bins above SPATIAL_MAX_FREQ_HZ
            above_alias = extractor.rfft_freqs > SPATIAL_MAX_FREQ_HZ
            self.assertTrue(np.all(chosen_res.spatial_mask_rfft[above_alias] == 0.0))

            print(
                f"[Grad-CAM Check] Pred={chosen_res.pred_label} (conf={chosen_res.pred_conf:.2f}) | "
                f"Grad-CAM std={np.std(chosen_res.gradcam_mel_64):.3f} | "
                f"Combined mel std={np.std(chosen_res.combined_mel_64):.3f}"
            )
        finally:
            extractor.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
