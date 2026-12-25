#include "es/layers/Tyres.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kTwoPi = 6.2831853f;
constexpr float kFz0 = 3500.f;  // nominal tyre load, N
float smooth(float a, float b, float x) {
  const float t = std::min(std::max((x - a) / (b - a), 0.f), 1.f);
  return t * t * (3 - 2 * t);
}
}  // namespace

Tyres::Tyres(float fs) : fs_(fs) {
  const float spread[4] = {1.0f, 1.04f, 0.97f, 1.02f};  // tyre-to-tyre variation
  for (int i = 0; i < 4; ++i) w_[i].fBase = 900.f * spread[i];
}

RadiatorTap Tyres::pointTap(int i) const {
  const bool front = i < 2, left = (i % 2) == 0;
  return {front ? 1.3f : -1.3f, left ? 0.78f : -0.78f, 0.1f, false, true};
}

float Tyres::noise() {
  rng_ = rng_ * 1664525u + 1013904223u;
  return float(int32_t(rng_)) * (1.f / 2147483648.f);
}

void Tyres::tune(Res& r, float hz, float q) {
  // two-pole resonator, unity peak gain
  const float w = kTwoPi * std::min(hz, 0.45f * fs_) / fs_;
  const float rad = std::exp(-w / (2.f * q));
  r.a1 = -2.f * rad * std::cos(w);
  r.a2 = rad * rad;
  r.b0 = (1.f - rad) * std::sqrt(1.f - 2.f * rad * std::cos(2.f * w) + rad * rad);
}

float Tyres::normSlip(const TyreContact& t) {
  // slip normalised by the grip peak (slip ratio 0.12, slip angle 8.5°)
  return std::max(std::fabs(t.slipRatio) / 0.12f, std::fabs(std::tan(t.slipAngle)) / 0.149f);
}

// ground that gives under a sliding tyre: grass, gravel, snow, sand and mud (which hiss as grass does: a prior)
static bool loose(const TyreContact& t) { return t.surface == 2 || t.surface == 3 || (t.surface >= 5 && t.surface <= 7); }

float Tyres::scrubDrive(const TyreContact& t) {
  if (t.load <= 0.f || loose(t)) return 0.f;
  return smooth(1.f, 2.f, normSlip(t)) * smooth(1.f, 12.f, t.slipSpeed) * std::min(t.load / kFz0, 2.f);
}

float Tyres::squealDrive(const TyreContact& t) {
  if (t.load <= 0.f || (t.surface >= 2 && t.surface != 8)) return 0.f;
  // sets in at the peak, not before it (prior: a tyre cornering hard but
  // within its grip is near silent; the owner heard it squeal too readily
  // with the onset at 0.75 of the peak)
  const float n = normSlip(t);
  const float onset = smooth(0.95f, 1.35f, n), slide = 1.f - 0.6f * smooth(2.f, 5.f, n);
  const float moving = smooth(0.5f, 2.f, t.slipSpeed);
  return onset * slide * moving * std::min(t.load / kFz0, 2.f);
}

bool Tyres::silent(const TyreContact* t) const {
  for (int i = 0; i < 4; ++i)
    if (w_[i].sq > 1e-4f || w_[i].sc > 1e-4f || w_[i].off > 1e-4f || squealDrive(t[i]) > 0.f || scrubDrive(t[i]) > 0.f ||
        (loose(t[i]) && t[i].load > 0.f && t[i].slipSpeed > 0.5f)) return false;
  return true;
}

void Tyres::next(const TyreContact* four) {
  const float a = 1.f - std::exp(-1.f / (0.015f * fs_));  // 15 ms smoothing of the drives
  for (int i = 0; i < 4; ++i) {
    Wheel& w = w_[i];
    const TyreContact& t = four[i];
    const bool off = loose(t) && t.load > 0.f;  // (glued gravel, 4: a slide scrubs, too rough to squeal)
    const float sq = squealDrive(t);
    const float sc = scrubDrive(t);
    // (sliding only: `Rolling` has the rolling)
    const float of = off ? smooth(0.5f, 12.f, t.slipSpeed) * std::min(t.load / kFz0, 2.f) : 0.f;
    w.sq += a * (sq - w.sq);
    w.sc += a * (sc - w.sc);
    w.off += a * (of - w.off);

    float y = 0;
    if (w.sq > 1e-4f) {
      // the squeal's pitch wanders slowly and rises a little with the slide
      w.wobT += 1.f / fs_;
      if (w.wobT > 0.05f) { w.wobT = 0; w.wob = 0.7f * w.wob + 0.3f * noise(); }
      const float f = w.fBase * (1.f + 0.12f * std::tanh(t.slipSpeed / 10.f) + 0.03f * w.wob);
      if ((int(w.wobT * fs_) & 63) == 0) {
        tune(w.tone[0], f, 40.f);
        tune(w.tone[1], 2.f * f, 30.f);
        tune(w.tone[2], 3.f * f, 25.f);
      }
      const float e = noise();
      const float g[3] = {1.f, 0.45f, 0.2f};
      for (int k = 0; k < 3; ++k) {
        Res& r = w.tone[k];
        const float v = r.b0 * e - r.a1 * r.y1 - r.a2 * r.y2;
        r.y2 = r.y1; r.y1 = v;
        y += g[k] * v;
      }
      // (the resonators pass ~1/29 of the noise's rms; measured in test_tyres)
      y *= 29.f * w.sq;  // ~1 Pa rms (94 dB) at 1 m at full squeal (prior)
    }
    if (w.sc > 1e-4f) {
      // scrub: white noise above ~300 Hz
      const float x = noise();
      const float c = std::exp(-kTwoPi * 300.f / fs_);
      w.hp1 = c * (w.hp1 + x - w.hpx);
      w.hpx = x;
      y += 0.8f * w.sc * w.hp1 * 1.7f;  // ~1 Pa rms in a full slide (prior)
    }
    if (w.off > 1e-4f) {
      // grass swish (low) or gravel crunch (sparse bursts, brighter)
      const float x = noise();
      if (t.surface == 3) {
        const float burst = (noise() > 0.6f) ? x : 0.1f * x;
        w.lp += 0.5f * (burst - w.lp);
        y += 1.6f * w.off * (burst - w.lp);
      } else {
        const float c = 1.f - std::exp(-kTwoPi * 400.f / fs_);
        w.lp += c * (x - w.lp);
        w.lp2 += c * (w.lp - w.lp2);
        y += 0.9f * w.off * w.lp2 * 4.f;
      }
    }
    out_[i] = gate() * y;
  }
}

}  // namespace es
