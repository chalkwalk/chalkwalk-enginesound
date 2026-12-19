#!/usr/bin/env python3
"""Spectrogram of a recording with its tracked engine orders drawn over it,
for checking an rpm curve by eye.

usage: plot.py IN.wav --cylinders N [--rpm IN.rpm.csv] [--out IN.png] [--fmax 1500]
       (several WAVs may be given; they are stacked)
"""
import argparse
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import load_mono, read_curve, stft_mag  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("wav", nargs="+")
    ap.add_argument("--cylinders", type=int, nargs="+", required=True)
    ap.add_argument("--fmax", type=float, default=1500)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    cyls = a.cylinders * len(a.wav) if len(a.cylinders) == 1 else a.cylinders
    fig, axes = plt.subplots(len(a.wav), 1, figsize=(12, 3.2 * len(a.wav)), squeeze=False)
    for ax, wav, n in zip(axes[:, 0], a.wav, cyls):
        x = load_mono(wav)
        spec, t, f = stft_mag(x, n=8192, hop=960)
        m = f <= a.fmax
        db = 20 * np.log10(spec[:, m].T + 1e-9)
        ax.imshow(db, origin="lower", aspect="auto", extent=[t[0], t[-1], 0, a.fmax],
                  vmin=db.max() - 70, vmax=db.max(), cmap="magma")
        curve = os.path.splitext(wav)[0] + ".rpm.csv"
        if os.path.exists(curve):
            tc, rc = read_curve(curve)
            for k, style in ((n / 2, "c-"), (n, "c--"), (0.5, "w:")):
                ax.plot(tc, rc * k / 60, style, lw=0.8, alpha=0.8)
        ax.set_title(f"{os.path.basename(wav)}  (cyan: firing order {n/2:g} and 2x; white dotted: order 0.5)", fontsize=9)
        ax.set_ylabel("Hz")
    axes[-1, 0].set_xlabel("s")
    fig.tight_layout()
    fig.savefig(a.out, dpi=80)
    print(a.out)


if __name__ == "__main__":
    main()
