#!/usr/bin/env python3
"""Track engine rpm from a recording, given its cylinder count (DESIGN §11).

A four-stroke fires rpm·N/120 times a second. Each candidate rpm is scored by
the whitened spectrum at its firing harmonics minus the level half-way between
them (which rejects octave errors), then a Viterbi path limits the slew rate (default 8000 rpm/s; free revs in neutral
climb faster, so pass --max-slew 20000 for those).

usage: rpm_track.py IN.wav --cylinders N [--seed-rpm R] [--min 500] [--max 9500] [--max-slew 8000] [--half-orders]
writes IN.rpm.csv (t, rpm) at a 10 ms hop.
"""
import argparse
import os
import sys

import numpy as np
from scipy.ndimage import median_filter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import FS, load_mono, stft_mag, write_curve  # noqa: E402

HOP = 480  # 10 ms


def salience(x, cylinders, rpm_grid, harmonics=6, fmax=1200.0):
    """Weighted harmonic sum of the whitened log spectrum, minus the level half-way
    between harmonics. Low harmonics weigh most; harmonics above fmax are ignored,
    because fixed pipe resonances up there would otherwise attract wrong candidates."""
    spec, t, f = stft_mag(x, n=8192, hop=HOP)
    logm = np.log(spec + 1e-9)
    white = logm - median_filter(logm, size=(1, 61), mode="nearest")
    df = f[1]
    fire = rpm_grid * cylinders / 120.0
    ks = np.arange(1, harmonics + 1)
    w = (1.0 / np.sqrt(ks))[None, :] * (np.outer(fire, ks + 0.5) < fmax)  # candidates x harmonics
    wsum = np.maximum(w.sum(axis=1), 1e-9)
    def at(freqs):  # linear interpolation at fractional bins
        b = np.clip(freqs / df, 0, spec.shape[1] - 2)
        i = b.astype(int)
        fr = (b - i)[None]
        return white[:, i] * (1 - fr) + white[:, i + 1] * fr
    s = ((at(np.outer(fire, ks)) - at(np.outer(fire, ks + 0.5))) * w[None]).sum(axis=2) / wsum[None]
    return s, t


def viterbi(s, step_rpm, grid_step, max_slew_rpm_s, seed_idx=None, penalty=0.019):
    """penalty is per grid step moved between frames; max_slew only bounds the search."""
    frames, n = s.shape
    reach = max(1, int(round(max_slew_rpm_s * HOP / FS / grid_step)))
    offsets = np.arange(-reach, reach + 1)
    cost = s[0].copy()
    if seed_idx is not None:
        cost -= penalty * 2 * np.abs(np.arange(n) - seed_idx)
    back = np.zeros((frames, n), dtype=np.int32)
    for i in range(1, frames):
        best = np.full(n, -np.inf)
        arg = np.zeros(n, dtype=np.int32)
        for o in offsets:
            src = np.arange(n) - o
            valid = (src >= 0) & (src < n)
            cand = np.full(n, -np.inf)
            cand[valid] = cost[src[valid]] - penalty * abs(o)
            better = cand > best
            best[better] = cand[better]
            arg[better] = src[better]
        cost = best + s[i]
        back[i] = arg
    path = np.zeros(frames, dtype=np.int32)
    path[-1] = int(np.argmax(cost))
    for i in range(frames - 1, 0, -1):
        path[i - 1] = back[i, path[i]]
    return path


def track(x, cylinders, rpm_min=500, rpm_max=9500, grid_step=10, max_slew=8000, seed_rpm=None,
          half_orders=False):
    """half_orders: score every half order (k·rpm/120) instead of the firing
    harmonics; for engines whose exhaust carries strong half orders (cross-plane
    V8 per bank, odd-fire), where the firing-harmonic score picks the wrong rpm."""
    grid = np.arange(rpm_min, rpm_max + grid_step, grid_step, dtype=np.float64)
    if half_orders:
        s, t = salience(x, 1, grid, harmonics=24, fmax=600.0)
    else:
        s, t = salience(x, cylinders, grid)
    seed_idx = None if seed_rpm is None else int(np.argmin(np.abs(grid - seed_rpm)))
    path = viterbi(s, grid_step, grid_step, max_slew, seed_idx)
    rpm = grid[path]
    # 150 ms moving average: the salience peak is broad, so the path jitters on it
    k = 15
    padded = np.concatenate([np.full(k // 2, rpm[0]), rpm, np.full(k // 2, rpm[-1])])
    return t, np.convolve(padded, np.ones(k) / k, mode="valid")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("wav")
    ap.add_argument("--cylinders", type=int, required=True)
    ap.add_argument("--seed-rpm", type=float)
    ap.add_argument("--min", type=float, default=500)
    ap.add_argument("--max", type=float, default=9500)
    ap.add_argument("--max-slew", type=float, default=8000)
    ap.add_argument("--half-orders", action="store_true", help="score every half order (strong half orders)")
    ap.add_argument("--out")
    a = ap.parse_args()
    x = load_mono(a.wav)
    t, rpm = track(x, a.cylinders, a.min, a.max, max_slew=a.max_slew, seed_rpm=a.seed_rpm, half_orders=a.half_orders)
    out = a.out or os.path.splitext(a.wav)[0] + ".rpm.csv"
    write_curve(out, t, rpm)
    print(f"{out}: {len(t)} frames, rpm {rpm.min():.0f}-{rpm.max():.0f}")


if __name__ == "__main__":
    main()
