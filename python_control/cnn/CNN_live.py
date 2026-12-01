"""Live sliding-window PyTorch CNN drone detector on 64-band log-mel spectrograms.

Can be run standalone from a microphone (`python cnn/CNN_live.py`) or imported by
`doa_tracker.acoustic` to classify the Raspberry Pi's USB measurement microphone
stream for the LCD and web dashboard spectrogram.

Uses CPU-only `torch` (`torch==2.6.0+cpu`) with a lightweight built-in Slaney
mel filterbank so heavy packages (`nvidia-cudnn`, `librosa`, `numba`, `scipy`)
do not need to be installed on the Raspberry Pi. Uses `librosa` automatically
if it happens to be installed (e.g. on a laptop).
"""

from __future__ import annotations

import queue
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

try:
    torch.set_num_threads(min(2, max(1, torch.get_num_threads())))
except Exception:
    pass

try:
    import librosa as _librosa
except ImportError:
    _librosa = None

# ==============================
# CONFIG
# ==============================
SAMPLE_RATE = 22050
WINDOW_SIZE = 1.0   # 1.0 s sliding window
HOP_SIZE = 0.5      # 0.5 s stride between CNN predictions
CONF_THRESHOLD = 0.55

N_FFT = 1024
HOP_LENGTH = 256
N_MELS = 64

CNN_DIR = Path(__file__).resolve().parent
DEFAULT_MODEL_PATH = CNN_DIR / "drone_cnn_4class.pth"
DEFAULT_MEL_DIR = CNN_DIR / "audio_mels"

_MEL_BASIS_CACHE: dict[tuple[int, int, int], tuple[np.ndarray, np.ndarray]] = {}


# ==============================
# MEL SPECTROGRAM & RESAMPLING
# ==============================
def _slaney_mel_basis(sr: int = SAMPLE_RATE, n_fft: int = N_FFT, n_mels: int = N_MELS) -> np.ndarray:
    """Exact Slaney-normalized mel filterbank matching `librosa.filters.mel`."""
    f_sp = 200.0 / 3.0
    min_log_hz = 1000.0
    min_log_mel = min_log_hz / f_sp
    logstep = np.log(6.4) / 27.0

    def hz_to_mel(freq: float) -> float:
        if freq >= min_log_hz:
            return float(min_log_mel + np.log(freq / min_log_hz) / logstep)
        return float(freq / f_sp)

    def mel_to_hz(mels: np.ndarray) -> np.ndarray:
        freqs = f_sp * mels
        mask = mels >= min_log_mel
        return np.where(mask, min_log_hz * np.exp(logstep * (mels - min_log_mel)), freqs)

    mels = np.linspace(hz_to_mel(0.0), hz_to_mel(sr / 2.0), n_mels + 2)
    mel_f = mel_to_hz(mels)
    fftfreqs = np.fft.rfftfreq(n_fft, 1.0 / sr)
    fdiff = np.diff(mel_f)
    ramps = np.subtract.outer(mel_f, fftfreqs)
    weights = np.zeros((n_mels, len(fftfreqs)), dtype=np.float32)
    for i in range(n_mels):
        lower = -ramps[i] / fdiff[i]
        upper = ramps[i + 2] / fdiff[i + 1]
        weights[i] = np.maximum(0.0, np.minimum(lower, upper))
    enorm = 2.0 / (mel_f[2:n_mels + 2] - mel_f[:n_mels])
    weights *= enorm[:, np.newaxis].astype(np.float32)
    return weights


def resample_audio(y: np.ndarray, orig_sr: int, target_sr: int = SAMPLE_RATE) -> np.ndarray:
    """Resample mono audio from `orig_sr` to `target_sr`."""
    samples = np.asarray(y, dtype=np.float32)
    if orig_sr == target_sr or samples.size == 0:
        return samples
    if _librosa is not None:
        return _librosa.resample(samples, orig_sr=orig_sr, target_sr=target_sr).astype(np.float32)
    target_len = max(1, int(round(len(samples) * target_sr / orig_sr)))
    spec = np.fft.rfft(samples)
    out_bins = target_len // 2 + 1
    new_spec = np.zeros(out_bins, dtype=spec.dtype)
    keep = min(len(spec), out_bins)
    new_spec[:keep] = spec[:keep]
    if target_len % 2 == 0 and out_bins < len(spec):
        new_spec[-1] = spec[out_bins - 1].real
    out = np.fft.irfft(new_spec, n=target_len) * (target_len / len(samples))
    return out.astype(np.float32)


def make_melspec(y: np.ndarray, sr: int = SAMPLE_RATE,
                 n_fft: int = N_FFT, hop_length: int = HOP_LENGTH, n_mels: int = N_MELS) -> np.ndarray:
    """64-band standardized log-mel spectrogram matching `Full_training_pipeline.py`."""
    samples = resample_audio(y, sr, SAMPLE_RATE) if sr != SAMPLE_RATE else np.asarray(y, dtype=np.float32)
    if _librosa is not None:
        mel = _librosa.feature.melspectrogram(
            y=samples, sr=SAMPLE_RATE, n_fft=n_fft, hop_length=hop_length, n_mels=n_mels
        )
        logmel = _librosa.power_to_db(mel, ref=np.max)
    else:
        key = (SAMPLE_RATE, n_fft, n_mels)
        if key not in _MEL_BASIS_CACHE:
            idx = np.arange(n_fft, dtype=np.float32)
            window = 0.5 - 0.5 * np.cos(2.0 * np.pi * idx / n_fft)
            _MEL_BASIS_CACHE[key] = (_slaney_mel_basis(SAMPLE_RATE, n_fft, n_mels), window)
        basis, window = _MEL_BASIS_CACHE[key]
        padded = np.pad(samples, n_fft // 2, mode="constant")
        frames = np.lib.stride_tricks.sliding_window_view(padded, n_fft)[::hop_length]
        power = np.abs(np.fft.rfft(frames * window, axis=-1)) ** 2
        mel = basis @ power.T
        ref = max(float(mel.max()), 1e-10)
        logmel = 10.0 * np.log10(np.maximum(mel, 1e-10)) - 10.0 * np.log10(ref)
        logmel = np.maximum(logmel, logmel.max() - 80.0)
    return ((logmel - logmel.mean()) / (logmel.std() + 1e-6)).astype(np.float32)


# ==============================
# MODEL ARCHITECTURE
# ==============================
class DroneCNN(nn.Module):
    def __init__(self, num_classes: int):
        super().__init__()
        self.features = nn.Sequential(
            nn.Conv2d(1, 16, 3, padding=1),
            nn.ReLU(),
            nn.MaxPool2d(2),
            nn.Conv2d(16, 32, 3, padding=1),
            nn.ReLU(),
            nn.MaxPool2d(2),
            nn.Conv2d(32, 64, 3, padding=1),
            nn.ReLU(),
            nn.AdaptiveAvgPool2d((1, 1)),
        )
        self.classifier = nn.Linear(64, num_classes)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = self.features(x)
        x = x.view(x.size(0), -1)
        return self.classifier(x)


def _resolve_classes(checkpoint, data_mel_dir: Path | str | None) -> list[str]:
    if isinstance(checkpoint, dict) and checkpoint.get("class_names"):
        return [str(c) for c in checkpoint["class_names"]]
    if data_mel_dir is not None and Path(data_mel_dir).is_dir():
        found = sorted(p.name for p in Path(data_mel_dir).iterdir() if p.is_dir())
        if found:
            return found
    return ["Drone", "Noise"]


class LiveDroneCNN:
    """Stateful sliding-window PyTorch CNN classifier for live mono audio streams."""

    def __init__(
        self,
        model_path: Path | str = DEFAULT_MODEL_PATH,
        data_mel_dir: Path | str | None = DEFAULT_MEL_DIR,
        conf_threshold: float = CONF_THRESHOLD,
        window_s: float = WINDOW_SIZE,
        hop_s: float = HOP_SIZE,
    ):
        self.model_path = Path(model_path)
        if not self.model_path.is_file():
            raise FileNotFoundError("CNN weights not found: {}".format(self.model_path))
        self.conf_threshold = float(conf_threshold)
        self.window_s = float(window_s)
        self.hop_s = float(hop_s)
        self.backend = "pytorch" + ("+librosa" if _librosa is not None else "+cpu")

        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        checkpoint = torch.load(self.model_path, map_location=self.device, weights_only=False)
        self.class_names = _resolve_classes(checkpoint, data_mel_dir)
        state_dict = checkpoint["model_state_dict"] if isinstance(checkpoint, dict) and "model_state_dict" in checkpoint else checkpoint
        self.model = DroneCNN(len(self.class_names))
        self.model.load_state_dict(state_dict)
        self.model.to(self.device)
        self.model.eval()

        drone_matches = [i for i, c in enumerate(self.class_names) if c.lower() == "drone"]
        if not drone_matches:
            drone_matches = [i for i, c in enumerate(self.class_names) if "drone" in c.lower()]
        if not drone_matches:
            raise ValueError("No 'Drone' class in CNN class_names: {}".format(self.class_names))
        self.drone_index = drone_matches[0]
        self.drone_class = self.class_names[self.drone_index]
        self.reset(SAMPLE_RATE)

    def reset(self, input_sr: int = SAMPLE_RATE) -> None:
        self.input_sr = int(input_sr)
        self._window_samples = max(64, int(round(self.window_s * self.input_sr)))
        self._hop_samples = max(1, int(round(self.hop_s * self.input_sr)))
        self._buffer = np.zeros(self._window_samples, dtype=np.float32)
        self._collected = 0
        self._since_hop = 0

    def predict_melspec(self, norm_logmel: np.ndarray) -> dict:
        arr = np.ascontiguousarray(norm_logmel, dtype=np.float32)
        mel_t = torch.frombuffer(bytearray(arr.tobytes()), dtype=torch.float32).reshape(1, 1, *arr.shape).to(self.device)
        with torch.no_grad():
            probs = [float(p) for p in torch.softmax(self.model(mel_t), dim=1)[0].detach().cpu().tolist()]

        cls_idx = max(range(len(probs)), key=probs.__getitem__)
        label = self.class_names[cls_idx]
        conf = probs[cls_idx]
        drone_prob = probs[self.drone_index]
        is_drone = (cls_idx == self.drone_index) and (conf >= self.conf_threshold)
        return {
            "label": label,
            "confidence": conf,
            "drone_prob": drone_prob,
            "is_drone": bool(is_drone),
            "probabilities": {name: float(p) for name, p in zip(self.class_names, probs)},
        }

    def predict_segment(self, y_seg: np.ndarray, sr: int | None = None) -> dict:
        mel = make_melspec(y_seg, sr=self.input_sr if sr is None else int(sr))
        return self.predict_melspec(mel)

    def feed(self, samples: np.ndarray) -> list[dict]:
        """Append mono audio samples at `self.input_sr` and return any new hop predictions."""
        data = np.asarray(samples, dtype=np.float32).ravel()
        results: list[dict] = []
        offset = 0
        total = len(data)
        while offset < total:
            until_hop = self._hop_samples - self._since_hop
            step = min(total - offset, until_hop)
            chunk = data[offset:offset + step]
            offset += step
            if step >= self._window_samples:
                self._buffer[:] = chunk[-self._window_samples:]
            else:
                self._buffer = np.roll(self._buffer, -step)
                self._buffer[-step:] = chunk
            self._collected = min(self._window_samples, self._collected + step)
            self._since_hop += step
            if self._since_hop >= self._hop_samples:
                self._since_hop = 0
                if self._collected >= self._window_samples:
                    results.append(self.predict_segment(self._buffer, sr=self.input_sr))
        return results


# ==============================
# STANDALONE CLI LOOP
# ==============================
def main() -> None:
    import sounddevice as sd

    detector = LiveDroneCNN()
    detector.reset(SAMPLE_RATE)
    print("Real-time Sliding Window CNN Initialized ({})".format(detector.backend))
    print("Classes:", detector.class_names, "\n")

    audio_queue: "queue.Queue[np.ndarray]" = queue.Queue()

    def audio_callback(indata, frames, time_info, status):
        if status:
            print(status, flush=True)
        audio_queue.put(indata[:, 0].copy())

    hop_samples = int(HOP_SIZE * SAMPLE_RATE)
    stream = sd.InputStream(
        channels=1,
        samplerate=SAMPLE_RATE,
        blocksize=hop_samples,
        dtype="float32",
        callback=audio_callback,
    )

    print("Listening with SLIDING WINDOW... Press Ctrl+C to stop.\n")
    with stream:
        while True:
            try:
                new_chunk = audio_queue.get()
                for res in detector.feed(new_chunk):
                    if res["is_drone"]:
                        print("[DETECTED] {} (Conf: {:.2f})".format(res["label"], res["confidence"]), flush=True)
                    else:
                        print("Background noise... (Top: {} {:.2f}, Drone prob: {:.2f})".format(
                            res["label"], res["confidence"], res["drone_prob"]), flush=True)
            except KeyboardInterrupt:
                print("\nStream stopped.")
                break


if __name__ == "__main__":
    main()
