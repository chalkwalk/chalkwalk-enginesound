#!/usr/bin/env python3
"""Build a blind A/B round: the model rendered at a reference's inferred rpm
curve against the reference itself (DESIGN §12). The rounds are made by a separate
script, named by ENGINESOUND_MAKE_ROUND.

usage: make_round.py --ref references/X.wav --preset presets/P.json --name ROUND
                     [--load auto|L] [--seconds 8] [--start 0] [--listener rear|bay]
The reference needs references/X.rpm.csv (from rpm_track.py).
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import FS, load_mono, read_curve, renderer  # noqa: E402
from scipy.io import wavfile  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
# where the rounds go, and the script that shuffles and serves them (not part of this project)
BLIND = os.environ.get("ENGINESOUND_BLIND", os.path.join(ROOT, "blind"))
BLINDWEB = os.environ.get("ENGINESOUND_MAKE_ROUND", "")


def render_bin():
    return renderer()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ref", required=True)
    ap.add_argument("--preset", required=True)
    ap.add_argument("--name", required=True)
    ap.add_argument("--load", default="auto", help="a number, or auto: 1.0 while rpm rises faster than 300 rpm/s, else 0.25")
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--listener", choices=["rear", "bay"], default="rear",
                    help="model listener; use bay for engine-bay recordings")
    a = ap.parse_args()
    curve = os.path.splitext(a.ref)[0] + ".rpm.csv"
    t, rpm = read_curve(curve)
    m = (t >= a.start) & (t <= a.start + a.seconds)
    with tempfile.TemporaryDirectory() as d:
        c = os.path.join(d, "curve.csv")
        with open(c, "w") as fh:
            fh.write("t,rpm,load\n")
            if a.load == "auto":
                slope = np.gradient(rpm, t)
                load = np.where(slope > 300, 1.0, 0.25)
                load = np.convolve(load, np.ones(5) / 5, mode="same")  # 50 ms ramps
            else:
                load = np.full(len(t), float(a.load))
            for ti, ri, li in zip(t[m] - a.start, rpm[m], load[m]):
                fh.write(f"{ti:.3f},{ri:.1f},{li:.3f}\n")
        model = os.path.join(d, "model.wav")
        subprocess.run([render_bin(), "--preset", a.preset, "--forced-rpm-curve", c, "--out", model,
                        "--listener", a.listener], check=True)
        _, y = wavfile.read(model)
        y = y.mean(axis=1) if y.ndim > 1 else y
        x = load_mono(a.ref)[int(a.start * FS):int((a.start + a.seconds) * FS)]
        ref = os.path.join(d, "reference.wav")
        mod = os.path.join(d, "model_mono.wav")
        wavfile.write(ref, FS, (x / max(1e-9, np.abs(x).max()) * 0.8).astype(np.float32))
        wavfile.write(mod, FS, (y / max(1e-9, np.abs(y).max()) * 0.8).astype(np.float32))
        spec = {"title": f"engine_sound: {a.name}",
                "brief": "Which side sounds more like a real engine? Use V (match level) before judging.",
                "columns": ["rather have", "note"],
                "pairs": [{"a": "reference.wav", "b": "model_mono.wav", "a_label": "reference", "b_label": "model",
                           "question": f"{os.path.basename(a.ref)} vs {os.path.basename(a.preset)}"}]}
        sp = os.path.join(d, "spec.json")
        json.dump(spec, open(sp, "w"))
        dest = os.path.join(BLIND, a.name)
        os.makedirs(BLIND, exist_ok=True)
        subprocess.run([sys.executable, BLINDWEB, sp, dest], check=True)
    print(f"round written to {dest}")


if __name__ == "__main__":
    main()
