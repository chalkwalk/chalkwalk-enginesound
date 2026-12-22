#include "es/layers/Rolling.h"
#include <algorithm>
#include <cmath>
#include <complex>

namespace es {
namespace {
constexpr float kPi = 3.14159265f;
constexpr float kA[8] = {83.1f, 89.2f, 87.7f, 93.1f, 100.1f, 96.7f, 86.8f, 76.2f};
constexpr float kB[8] = {30.0f, 41.5f, 38.9f, 25.7f, 32.5f, 37.2f, 39.0f, 40.0f};
constexpr int kEvery = 32;  // samples between level updates
}  // namespace

float Rolling::powerDb(int b, float v) { return kA[b] + kB[b] * std::log10(std::max(v, 0.1f) * 3.6f / 70.f); }

Rolling::Rolling(float fs) : fs_(fs) {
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
    w.on += a * ((t.load > 0.f && t.surface < 2 ? 1.f : 0.f) - w.on);
    if (set)
      for (int b = 0; b < kBands; ++b)  // a quarter of the power; at 1 m over a hard plane
        w.g[b] = unit_[b] * 2e-5f * std::pow(10.f, (powerDb(b, v_) - 6.02f - 8.f) / 20.f);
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
      y += w.g[b] * in;
    }
    out_[i] = gate() * w.on * y;
  }
}

}  // namespace es
