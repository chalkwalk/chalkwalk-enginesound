#include "es/layers/Rolling.h"
#include <algorithm>
#include <cmath>
#include <complex>

namespace es {
namespace {
constexpr float kPi = 3.14159265f;
constexpr float kA[8] = {83.1f, 89.2f, 87.7f, 93.1f, 100.1f, 96.7f, 86.8f, 76.2f};
constexpr float kB[8] = {30.0f, 41.5f, 38.9f, 25.7f, 32.5f, 37.2f, 39.0f, 40.0f};
// Loose gravel over asphalt, dB per octave. Its sum is measured: a car at 7.5 m is 3-4 dB(A) louder on
// gravel at 50 km/h, 2 at 70 (Leipus et al., Baltic J. Road Bridge Eng. 5(3), 2010); here 3 at any speed. Its shape
// is a prior: a rough surface drives the tyre below 1 kHz, stones click above it.
constexpr float kGravel[8] = {11.f, 11.f, 10.f, 8.f, 2.f, 2.f, 6.f, 10.f};
// Grass: no measurement found. Prior: 3 dB(A) quieter than asphalt (the owner's judgement, 2026-12-22): uneven
// ground below 500 Hz, and soft, so neither tread slap nor air pumping above; the blades' swish on top.
constexpr float kGrass[8] = {7.6f, 7.6f, 6.6f, 3.6f, -3.4f, -6.4f, -4.4f, -0.4f};
// Gravel glued down with resin: no measurement found. Prior: as rough as loose gravel to the tyre (its bands
// below 1 kHz), with no stones to click; the gaps between them let the air out from under the tread.
constexpr float kBonded[8] = {11.f, 11.f, 10.f, 8.f, 2.f, -2.f, -3.f, -3.f};
constexpr float kStonesPerM = 30.f, kStoneS = 0.0015f;  // stones struck per metre and wheel, and a click's decay (priors)
constexpr int kEvery = 32;  // samples between level updates
}  // namespace

float Rolling::powerDb(int b, float v, int surface) {
  return kA[b] + kB[b] * std::log10(std::max(v, 0.1f) * 3.6f / 70.f) + (surface == 4 ? kBonded[b] : surface == 3 ? kGravel[b] : surface == 2 ? kGrass[b] : 0.f);
}

Rolling::Rolling(float fs) : fs_(fs), stoneDecay_(std::exp(-1.f / (kStoneS * fs))) {
  for (int b = 0; b < kBands; ++b) {
    const float f0 = 62.5f * float(1 << b), w = 2.f * kPi * f0 / fs_, al = std::sin(w) / (2.f * 1.1f);
    b0_[b] = al / (1.f + al);
    a1_[b] = -2.f * std::cos(w) / (1.f + al);
    a2_[b] = (1.f - al) / (1.f + al);
  }
  // what each band's filters pass of the noise below (rms² 1/3, spread to fs/2) into each octave
  double into[kBands][kBands] = {}, all[kBands] = {}, own[kBands], want[kBands];
  const int n = 20000;
  for (int b = 0; b < kBands; ++b) {
    for (int k = 0; k < n; ++k) {
      const std::complex<double> z = std::polar(1.0, -double(kPi) * (k + 0.5) / n);
      const std::complex<double> h = double(b0_[b]) * (1.0 - z * z) / (1.0 + double(a1_[b]) * z + double(a2_[b]) * z * z);
      const double p = std::norm(h * h * h) / n / 3.0;
      const int oct = int(std::floor(std::log2((k + 0.5) / n * 0.5 * fs_ / 62.5) + 0.5));
      if (oct >= 0 && oct < kBands) into[b][oct] += p;
      all[b] += p;
    }
    own[b] = want[b] = std::pow(10.0, powerDb(b, 25.f) / 10.0);
  }
  // each band's power, so that every octave comes out right with its neighbours' skirts in it (at 90 km/h)
  for (int pass = 0; pass < 30; ++pass)
    for (int o = 0; o < kBands; ++o) {
      double got = 0;
      for (int b = 0; b < kBands; ++b) got += own[b] * into[b][o] / all[b];
      own[o] *= want[o] / got;
    }
  for (int b = 0; b < kBands; ++b) unit_[b] = float(std::sqrt(own[b] / want[b] / all[b]));
}

void Rolling::pre(const EngineState& s, Network&) {
  const float a = 1.f / (0.015f * fs_);
  float v = 0;
  for (const TyreContact& t : s.tyres) v = std::max(v, t.rollSpeed);
  v_ += a * (v - v_);
  if (v_ < 0.3f) { for (float& o : out_) o = 0.f; return; }
  const bool set = tick_ == 0;
  tick_ = (tick_ + 1) % kEvery;
  for (int i = 0; i < 4; ++i) {
    Wheel& w = w_[i];
    const TyreContact& t = s.tyres[i];
    w.on += a * ((t.load > 0.f ? 1.f : 0.f) - w.on);
    if (set)
      for (int b = 0; b < kBands; ++b) {  // a quarter of the power; at 1 m over a hard plane
        const float g = unit_[b] * 2e-5f * std::pow(10.f, (powerDb(b, v_, t.surface) - 6.02f - 8.f) / 20.f);
        w.g[b] += 0.1f * (g - w.g[b]);  // ~7 ms from one surface to the next
      }
    // gravel's stones: clicks at random, about 1 in rms; far apart they crunch, close together they roar
    float click = 1.f;
    if (t.surface == 3) {
      const float rate = std::max(kStonesPerM * v_, 5.f);
      rng_ = rng_ * 1664525u + 1013904223u;
      w.stones *= stoneDecay_;
      if (float(rng_ >> 8) * (1.f / 16777216.f) < rate / fs_) w.stones += 1.f;
      const float m = rate * kStoneS;
      click = w.stones / std::sqrt(m * (0.5f + m));
    }
    float y = 0;
    for (int b = 0; b < kBands; ++b) {
      // (noise of its own: from one noise, neighbouring bands cancel where they meet)
      rng_ = rng_ * 1664525u + 1013904223u;
      const float x = float(int32_t(rng_)) * (1.f / 2147483648.f);
      float in = x, in2 = w.x[b][1];  // each stage's input now and two samples ago
      for (auto& stage : w.y) {
        float(&p)[2] = stage[b];
        const float u = b0_[b] * (in - in2) - a1_[b] * p[0] - a2_[b] * p[1];
        in = u;
        in2 = p[1];
        p[1] = p[0]; p[0] = u;
      }
      w.x[b][1] = w.x[b][0]; w.x[b][0] = x;
      y += w.g[b] * (b >= 4 ? click : 1.f) * in;
    }
    out_[i] = gate() * w.on * y;
  }
}

}  // namespace es
