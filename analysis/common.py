"""Shared helpers for the offline analysis (DESIGN §11)."""
import os
import shutil
import subprocess
import tempfile

import numpy as np
from scipy.io import wavfile

FS = 48000


def load_mono(path):
    """Any audio file -> mono float32 at 48 kHz (ffmpeg converts non-WAV or other rates)."""
    try:
        sr, x = wavfile.read(path)
        if x.dtype.kind == "i":
            x = x.astype(np.float32) / np.iinfo(x.dtype).max
        x = x.astype(np.float32)
        if x.ndim > 1:
            x = x.mean(axis=1)
        if sr == FS:
            return x
    except (ValueError, OSError):
        pass
    if not shutil.which("ffmpeg"):
        raise RuntimeError(f"{path}: not a 48 kHz WAV and ffmpeg is not installed")
    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "x.wav")
        subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", path, "-ac", "1", "-ar", str(FS),
                        "-c:a", "pcm_f32le", out], check=True)
        _, x = wavfile.read(out)
    return x.astype(np.float32)


def stft_mag(x, n=8192, hop=480):
    """Magnitude STFT, Hann window. Returns (frames x bins), frame times (centre), bin freqs."""
    w = np.hanning(n).astype(np.float32)
    pad = np.concatenate([np.zeros(n // 2, np.float32), x, np.zeros(n // 2, np.float32)])
    frames = 1 + max(0, (len(pad) - n) // hop)
    idx = np.arange(n)[None, :] + hop * np.arange(frames)[:, None]
    spec = np.abs(np.fft.rfft(pad[idx] * w, axis=1)).astype(np.float32)
    t = np.arange(frames) * hop / FS
    f = np.fft.rfftfreq(n, 1 / FS)
    return spec, t, f


def write_curve(path, t, rpm, load=None):
    with open(path, "w") as fh:
        fh.write("t,rpm" + (",load" if load is not None else "") + "\n")
        for i in range(len(t)):
            fh.write(f"{t[i]:.3f},{rpm[i]:.1f}" + (f",{load[i]:.3f}" if load is not None else "") + "\n")


def read_curve(path):
    data = np.genfromtxt(path, delimiter=",", names=True)
    return data["t"], data["rpm"]
