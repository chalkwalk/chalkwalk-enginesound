"""Tests for the analysis tools. Run: python3 -m unittest discover analysis"""
import os
import subprocess
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import load_mono  # noqa: E402
from orders import ORDERS, order_levels  # noqa: E402
from rpm_track import track  # noqa: E402

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
RENDER = os.path.join(ROOT, f"build-{os.environ.get('USER', 'user')}", "render", "es-render")


def render_sweep(d):
    """A 2000->6000 rpm I4 sweep, exhaust only: the tracker is tested on firing
    harmonics. (The block layer's cylinder-dependent coupling adds dense half
    orders at 0.5-3 kHz, as a real engine bay has; the Rover tracks despite it.)"""
    curve = os.path.join(d, "sweep.csv")
    with open(curve, "w") as fh:
        fh.write("t,rpm,load\n")
        for t in np.arange(0, 6.01, 0.1):
            fh.write(f"{t:.2f},{2000 + 4000 * t / 6:.1f},0.9\n")
    out = os.path.join(d, "sweep.wav")
    subprocess.run([RENDER, "--preset", os.path.join(ROOT, "presets", "i4_na.json"),
                    "--forced-rpm-curve", curve, "--out", out, "--solo", "combustion"], check=True)
    return out


@unittest.skipUnless(os.path.exists(RENDER), "es-render not built")
class AnalysisTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory()
        cls.wav = render_sweep(cls.dir.name)
        cls.x = load_mono(cls.wav)

    @classmethod
    def tearDownClass(cls):
        cls.dir.cleanup()

    def test_rpm_track_synthetic(self):
        t, rpm = track(self.x, 4)
        truth = 2000 + 4000 * np.clip(t, 0, 6) / 6
        m = (t > 0.5) & (t < 5.8)
        err = np.abs(rpm[m] - truth[m]) / truth[m]
        self.assertLess(np.percentile(err, 95), 0.02, f"95th percentile error {np.percentile(err, 95):.3f}")

    def test_orders_peak(self):
        t = np.arange(0, 6.0, 0.01)
        table = order_levels(self.x, t, 2000 + 4000 * t / 6)
        mean = np.mean(list(table.values()), axis=0)
        self.assertEqual(ORDERS[int(np.argmax(mean))], 2.0)


if __name__ == "__main__":
    unittest.main()


class SpectrumTest(unittest.TestCase):
    def test_peak_q_of_known_resonator(self):
        # two-pole resonator at 1 kHz with Q 20: measured Q within 15 %
        from scipy.signal import lfilter
        from spectrum import peaks_of
        f0, q, fs = 1000.0, 20.0, 48000
        r = np.exp(-np.pi * f0 / q / fs)
        th = 2 * np.pi * f0 / fs
        x = np.zeros(1 << 16); x[0] = 1
        y = lfilter([1], [1, -2 * r * np.cos(th), r * r], x)
        n = 1 << 18
        f = np.fft.rfftfreq(n, 1 / fs)
        h = 20 * np.log10(np.abs(np.fft.rfft(y, n)) + 1e-30)
        h -= h.max()
        pk = [p for p in peaks_of(f, h) if p[1] > -1]
        self.assertEqual(len(pk), 1)
        self.assertAlmostEqual(pk[0][0], f0, delta=5)
        self.assertLess(abs(pk[0][2] / q - 1), 0.15)


def order_levels_re_firing(x, rpm, firing_order, fs=48000):
    """Peak level at each half order 0.5..8 relative to the firing order (dB)."""
    from scipy.signal import welch
    f, p = welch(x, fs, nperseg=65536, noverlap=49152)
    lv = []
    for o in np.arange(0.5, 8.01, 0.5):
        m = (f > o * rpm / 60 * 0.985) & (f < o * rpm / 60 * 1.015)
        lv.append(10 * np.log10(p[m].max()))
    lv = np.array(lv)
    return lv - lv[int(firing_order * 2) - 1]


@unittest.skipUnless(os.path.exists(RENDER), "es-render not built")
class V8WarbleTest(unittest.TestCase):
    def test_crossplane_half_orders(self):
        # The Dodge V8 tailpipe reference at 2170 rpm has half orders averaging
        # -14.6 dB re the firing order (docs/analysis/2026-12-18-spectrum.md).
        with tempfile.TemporaryDirectory() as d:
            curve = os.path.join(d, "c.csv")
            with open(curve, "w") as fh:
                fh.write("t,rpm,load\n0,2170,0.35\n3,2170,0.35\n")
            out = os.path.join(d, "v8.wav")
            subprocess.run([RENDER, "--preset", os.path.join(ROOT, "presets", "v8_crossplane.json"),
                            "--forced-rpm-curve", curve, "--out", out], check=True)
            x = load_mono(out)[24000:]
        lv = order_levels_re_firing(x, 2170, 4)
        half = lv[0::2].mean()
        self.assertGreater(half, -20.0, f"half orders mean {half:.1f} dB re firing")
