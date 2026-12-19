#!/usr/bin/env python3
"""Power-spectrum analysis (DESIGN §12 measurements).

ltas:    long-term average spectra (Welch) of several recordings, each
         normalised to equal power in 100 Hz-8 kHz, with third-octave band levels.
         usage: spectrum.py ltas A.wav B.wav ... [--start S --seconds T] --out ltas.png
netresp: the exhaust network's transfer function from an es-netir WAV
         (radiated / valve flow), with its resonance peaks, their Q and T60.
         usage: spectrum.py netresp ir.wav [ir2.wav ...] [--absolute] --out net.png
"""
import argparse
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.io import wavfile  # noqa: E402
from scipy.signal import find_peaks, welch  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import FS, load_mono  # noqa: E402

THIRDS = 1000.0 * 2.0 ** (np.arange(-17, 14) / 3.0)  # 20 Hz .. 20 kHz


def third_octaves(f, p):
    out = []
    for fc in THIRDS:
        m = (f >= fc / 2 ** (1 / 6)) & (f < fc * 2 ** (1 / 6))
        out.append(10 * np.log10(p[m].sum() + 1e-20) if m.any() else np.nan)
    return np.array(out)


def ltas(x, nper=8192):
    f, p = welch(x, FS, nperseg=nper, noverlap=nper // 2, window="hann")
    band = (f >= 100) & (f <= 8000)
    return f, p / p[band].sum()


def cmd_ltas(a):
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 8))
    rows = []
    for path in a.wav:
        x = load_mono(path)
        if a.seconds:
            x = x[int(a.start * FS):int((a.start + a.seconds) * FS)]
        f, p = ltas(x)
        t = third_octaves(f, p)
        rows.append((os.path.basename(path), t))
        ax1.semilogx(f[1:], 10 * np.log10(p[1:] + 1e-20), lw=0.7, label=os.path.basename(path))
        ax2.semilogx(THIRDS, t, "o-", ms=3, label=os.path.basename(path))
    for ax in (ax1, ax2):
        ax.set_xlim(20, 20000); ax.grid(True, which="both", alpha=0.3); ax.legend(fontsize=8)
    ax1.set_ylabel("dB (equal power 100 Hz-8 kHz)"); ax2.set_ylabel("third-octave dB"); ax2.set_xlabel("Hz")
    fig.tight_layout(); fig.savefig(a.out, dpi=80)
    print("third-octave levels, dB (equal power 100 Hz-8 kHz); last column = 2nd minus 1st")
    for i, fc in enumerate(THIRDS):
        vals = [r[1][i] for r in rows]
        diff = f"{vals[1] - vals[0]:+6.1f}" if len(vals) > 1 else ""
        print(f"{fc:8.0f} Hz " + " ".join(f"{v:6.1f}" for v in vals) + "  " + diff)
    print(a.out)


def peaks_of(f, hdb, fmin=20, fmax=8000, prom=6):
    m = (f >= fmin) & (f <= fmax)
    idx, _ = find_peaks(hdb[m], prominence=prom)
    idx = np.nonzero(m)[0][idx]
    out = []
    for i in idx:
        lo = i
        while lo > 0 and hdb[lo] > hdb[i] - 3: lo -= 1
        hi = i
        while hi < len(hdb) - 1 and hdb[hi] > hdb[i] - 3: hi += 1
        bw = max(f[hi] - f[lo], f[1])
        q = f[i] / bw
        out.append((f[i], hdb[i], q, 2.2 * q / f[i]))  # envelope exp(-π·bw·t): T60 = ln(1000)/(π·bw) ≈ 2.2·Q/f
    return out


def cmd_netresp(a):
    fig, ax = plt.subplots(figsize=(11, 5))
    for path in a.wav:
        sr, w = wavfile.read(path)
        rad, u = w[:, 0].astype(np.float64), w[:, 1].astype(np.float64)
        n = 1 << int(np.ceil(np.log2(len(rad))))
        R, U = np.fft.rfft(rad, n), np.fft.rfft(u, n)
        f = np.fft.rfftfreq(n, 1 / sr)
        H = np.abs(R) / (np.abs(U) + 1e-30)
        hdb = 20 * np.log10(H + 1e-30)
        if not a.absolute:
            hdb -= np.max(hdb[(f > 20) & (f < 8000)])
        ax.semilogx(f[1:], hdb[1:], lw=0.7, label=os.path.basename(path))
        print(f"{os.path.basename(path)}: peaks (Hz, dB re max, Q, T60 s)")
        for fp, lv, q, t60 in peaks_of(f, hdb):
            if a.absolute or lv > -40:
                print(f"  {fp:8.1f}  {lv:6.1f}  Q {q:6.1f}  T60 {t60:6.3f}")
    ax.set_xlim(20, 20000); ax.grid(True, which="both", alpha=0.3)
    if not a.absolute:
        ax.set_ylim(-80, 5)
    ax.set_xlabel("Hz"); ax.set_ylabel(("dB" if a.absolute else "dB re max") + " (radiated / valve flow)"); ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(a.out, dpi=80)
    print(a.out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["ltas", "netresp"])
    ap.add_argument("wav", nargs="+")
    ap.add_argument("--start", type=float, default=0)
    ap.add_argument("--seconds", type=float, default=0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--absolute", action="store_true", help="netresp: don't normalise each curve to its peak")
    a = ap.parse_args()
    {"ltas": cmd_ltas, "netresp": cmd_netresp}[a.cmd](a)


if __name__ == "__main__":
    main()
