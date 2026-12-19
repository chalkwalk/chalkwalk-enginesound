#!/usr/bin/env python3
"""Order levels against rpm (DESIGN §12 measurements).

For each 10 ms frame, the level at engine orders 0.5..8 (step 0.5) at the
tracked rpm, averaged in 500 rpm bins. Order o sits at o·rpm/60 Hz; a
four-stroke's firing order is N/2.

usage: orders.py IN.wav --rpm IN.rpm.csv --cylinders N [--out IN.orders.csv]
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import load_mono, read_curve, stft_mag  # noqa: E402

ORDERS = np.arange(0.5, 8.01, 0.5)


def order_levels(x, t_curve, rpm_curve, bin_rpm=500):
    spec, t, f = stft_mag(x, n=8192, hop=480)
    rpm = np.interp(t, t_curve, rpm_curve)
    df = f[1]
    db = 20 * np.log10(spec + 1e-9)
    idx = np.clip(np.rint(np.outer(rpm / 60.0, ORDERS) / df).astype(int), 0, spec.shape[1] - 1)
    # peak within ±1 bin, to tolerate small tracking error
    lv = np.maximum.reduce([np.take_along_axis(db, np.clip(idx + d, 0, spec.shape[1] - 1), axis=1) for d in (-1, 0, 1)])
    bins = (rpm // bin_rpm).astype(int)
    table = {}
    for b in np.unique(bins):
        m = bins == b
        if m.sum() >= 5:
            table[int(b * bin_rpm)] = lv[m].mean(axis=0)
    return table


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("wav")
    ap.add_argument("--rpm", required=True)
    ap.add_argument("--cylinders", type=int, required=True)
    ap.add_argument("--out")
    a = ap.parse_args()
    x = load_mono(a.wav)
    t, r = read_curve(a.rpm)
    table = order_levels(x, t, r)
    out = a.out or os.path.splitext(a.wav)[0] + ".orders.csv"
    with open(out, "w") as fh:
        fh.write("rpm_bin," + ",".join(f"o{o:g}" for o in ORDERS) + "\n")
        for b, lv in sorted(table.items()):
            fh.write(f"{b}," + ",".join(f"{v:.1f}" for v in lv) + "\n")
    firing = a.cylinders / 2
    print(f"{out}: firing order {firing:g}")
    for b, lv in sorted(table.items()):
        top = ORDERS[np.argsort(lv)[::-1][:3]]
        print(f"  {b:5d}-{b + 499:5d} rpm: strongest orders {', '.join(f'{o:g}' for o in top)}")


if __name__ == "__main__":
    main()
