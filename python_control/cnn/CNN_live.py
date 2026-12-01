"""Live sliding-window CNN drone detector on 64-band log-mel spectrograms.

Can be run standalone from a microphone (`python cnn/CNN_live.py`) or imported by
`doa_tracker.acoustic` to classify the Raspberry Pi's USB measurement microphone
stream for the LCD and web dashboard spectrogram.

Uses PyTorch + librosa when installed, and falls back to an exact NumPy
implementation of the same Slaney mel filterbank and 3-conv `DroneCNN` weights
(`drone_cnn_4class.pth`) when running inside a lean Raspberry Pi virtualenv.
"""

from __future__ import annotations

import io
import os
import pickle
import queue
import zipfile
from collections import OrderedDict
from pathlib import Path

import numpy as np

try:
    import librosa as _librosa
except ImportError:
    _librosa = None

try:
    import torch as _torch
    import torch.nn as _nn
except ImportError:
    _torch = None
    _nn = None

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


_MEL_BASIS_CACHE: dict[tuple[int, int, int], tuple[np.ndarray, np.ndarray]] = {}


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
# MODEL ARCHITECTURE & FALLBACK
# ==============================
if _nn is not None:
    class DroneCNN(_nn.Module):
        def __init__(self, num_classes: int):
            super().__init__()
            self.features = _nn.Sequential(
                _nn.Conv2d(1, 16, 3, padding=1),
                _nn.ReLU(),
                _nn.MaxPool2d(2),
                _nn.Conv2d(16, 32, 3, padding=1),
                _nn.ReLU(),
                _nn.MaxPool2d(2),
                _nn.Conv2d(32, 64, 3, padding=1),
                _nn.ReLU(),
                _nn.AdaptiveAvgPool2d((1, 1)),
            )
            self.classifier = _nn.Linear(64, num_classes)

        def forward(self, x):
            x = self.features(x)
            x = x.view(x.size(0), -1)
            return self.classifier(x)
else:
    DroneCNN = None


def _load_checkpoint_numpy(model_path: Path) -> dict:
    """Read a PyTorch zip checkpoint's float32 tensors without requiring `torch`."""
    with zipfile.ZipFile(model_path, "r") as zf:
        pkl_names = [n for n in zf.namelist() if n.endswith("/data.pkl") or n == "data.pkl"]
        if not pkl_names:
            raise RuntimeError("Invalid .pth archive (missing data.pkl): {}".format(model_path))
        pkl_entry = pkl_names[0]
        prefix = pkl_entry[:-len("data.pkl")]

        class _Unpickler(pickle.Unpickler):
            def persistent_load(self, pid):
                _, _, key, _, numel = pid
                raw = zf.read("{}data/{}".format(prefix, key))
                return np.frombuffer(raw, dtype=np.float32, count=numel).copy()

            def find_class(self, module, name):
                if module == "torch._utils" and name == "_rebuild_tensor_v2":
                    def _rebuild(storage, offset, size, stride, requires_grad, backward_hooks, metadata=None):
                        count = int(np.prod(size)) if size else 1
                        return storage[offset:offset + count].reshape(size)
                    return _rebuild
                if module == "collections" and name == "OrderedDict":
                    return OrderedDict
                return super().find_class(module, name)

        return _Unpickler(io.BytesIO(zf.read(pkl_entry))).load()


def _conv2d_3x3_relu(x: np.ndarray, weight: np.ndarray, bias: np.ndarray) -> np.ndarray:
    padded = np.pad(x, ((0, 0), (1, 1), (1, 1)), mode="constant")
    windows = np.lib.stride_tricks.sliding_window_view(padded, (3, 3), axis=(1, 2))
    out = np.einsum("ihwxy,oixy->ohw", windows, weight, optimize=True) + bias[:, None, None]
    return np.maximum(out, 0.0)


def _maxpool2d_2x2(x: np.ndarray) -> np.ndarray:
    c, h, w = x.shape
    h2, w2 = h // 2, w // 2
    return x[:, :h2 * 2, :w2 * 2].reshape(c, h2, 2, w2, 2).max(axis=(2, 4))


def _forward_numpy(mel: np.ndarray, state_dict: dict) -> np.ndarray:
    x = mel[np.newaxis, :, :].astype(np.float32)
    x = _maxpool2d_2x2(_conv2d_3x3_relu(x, state_dict["features.0.weight"], state_dict["features.0.bias"]))
    x = _maxpool2d_2x2(_conv2d_3x3_relu(x, state_dict["features.3.weight"], state_dict["features.3.bias"]))
    x = _conv2d_3x3_relu(x, state_dict["features.6.weight"], state_dict["features.6.bias"])
    pooled = x.mean(axis=(1, 2))
    logits = state_dict["classifier.weight"] @ pooled + state_dict["classifier.bias"]
    exp = np.exp(logits - logits.max())
    return (exp / exp.sum()).astype(np.float32)


def _resolve_classes(checkpoint, data_mel_dir: Path | str | None) -> list[str]:
    if isinstance(checkpoint, dict) and checkpoint.get("class_names"):
        return [str(c) for c in checkpoint["class_names"]]
    if data_mel_dir is not None and Path(data_mel_dir).is_dir():
        mel_root = Path(data_mel_dir)
        found = sorted(p.name for p in mel_root.iterdir() if p.is_dir())
        if found:
            return found
    return ["Drone", "Noise"]


class LiveDroneCNN:
    """Stateful sliding-window CNN classifier for live mono audio streams."""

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

        if _torch is not None:
            self.device = "cuda" if _torch.cuda.is_available() else "cpu"
            checkpoint = _torch.load(self.model_path, map_location=self.device)
            self.class_names = _resolve_classes(checkpoint, data_mel_dir)
            state_dict = checkpoint["model_state_dict"] if isinstance(checkpoint, dict) and "model_state_dict" in checkpoint else checkpoint
            self.model = DroneCNN(len(self.class_names))
            self.model.load_state_dict(state_dict)
            self.model.to(self.device)
            self.model.eval()
            self._np_state = None
            self.backend = "pytorch" + ("+librosa" if _librosa is not None else "+numpy-mel")
        else:
            self.device = "cpu"
            checkpoint = _load_checkpoint_numpy(self.model_path)
            self.class_names = _resolve_classes(checkpoint, data_mel_dir)
            self._np_state = checkpoint["model_state_dict"] if isinstance(checkpoint, dict) and "model_state_dict" in checkpoint else checkpoint
            self.model = None
            self.backend = "numpy" + ("+librosa" if _librosa is not None else "")

        drone_matches = [i for i, c in enumerate(self.class_names) if c.lower() == "drone"]
        if not drone_matches:
            drone_matches = [i for i, c in enumerate(self.class_names) if "drone" in c.lower()]
        if not drone_matches:
            raise ValueError("No 'Drone' class in CNN class_names: {}".format(self.class_names))
        self.drone_index = drone_matches[0]
        self.drone_class = self.class_names[self.drone_index]

        self.input_sr = SAMPLE_RATE
        self._window_samples = int(round(self.window_s * SAMPLE_RATE))
        self._hop_samples = max(1, int(round(self.hop_s * SAMPLE_RATE)))
        self._buffer = np.zeros(self._window_samples, dtype=np.float32)
        self._collected = 0
        self._since_hop = 0

    def reset(self, input_sr: int = SAMPLE_RATE) -> None:
        self.input_sr = int(input_sr)
        self._window_samples = max(64, int(round(self.window_s * self.input_sr)))
        self._hop_samples = max(1, int(round(self.hop_s * self.input_sr)))
        self._buffer = np.zeros(self._window_samples, dtype=np.float32)
        self._collected = 0
        self._since_hop = 0

    def predict_melspec(self, norm_logmel: np.ndarray) -> dict:
        if self.model is not None and _torch is not None:
            mel_t = _torch.tensor(norm_logmel, dtype=_torch.float32, device=self.device).unsqueeze(0).unsqueeze(0)
            with _torch.no_grad():
                probs = _torch.softmax(self.model(mel_t), dim=1)[0].detach().cpu().numpy()
        else:
            probs = _forward_numpy(norm_logmel, self._np_state)

        cls_idx = int(np.argmax(probs))
        label = self.class_names[cls_idx]
        conf = float(probs[cls_idx])
        drone_prob = float(probs[self.drone_index])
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
