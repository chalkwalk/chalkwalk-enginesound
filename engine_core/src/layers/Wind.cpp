#include "es/layers/Wind.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kPi = 3.14159265f;
constexpr float kRefU = 130.f / 3.6f, kRefP = 0.317f;  // 84 dB
constexpr int kEvery = 32;                             // samples between filter updates
constexpr float kGust = 0.04f, kEddy = 10.f;           // share of the speed; m
}  // namespace

Wind::Wind(float fs) : fs_(fs) {}

float Wind::noise() {
  rng_ = rng_ * 1664525u + 1013904223u;
  return float(int32_t(rng_)) * (1.f / 2147483648.f);
}

float Wind::level(float u, float dragArea) {
  if (u <= 0.f || dragArea <= 0.f) return 0.f;
  return kRefP * std::pow(u / kRefU, 3.15f) * std::sqrt(dragArea / 0.65f);
}

void Wind::pre(const EngineState& s, Network&) {
  u_ += (std::max(s.airSpeedMs, 0.f) - u_) / (0.05f * fs_);
  if (u_ < 1.f) { out_[0] = out_[1] = 0.f; return; }
  const bool set = tick_ == 0;
  tick_ = (tick_ + 1) % kEvery;
  for (int i = 0; i < 2; ++i) {
    Side& w = side_[i];
    if (set) {
      // noise through two poles at the rate eddies of ~10 m pass, scaled to unit rms
      const float a = 1.f - std::exp(-2.f * kPi * u_ / kEddy * kEvery / fs_);
      w.gust += a * (noise() - w.gust);
      w.gust2 += a * (w.gust - w.gust2);
      const float u = u_ * (1.f + kGust * std::clamp(w.gust2 * std::sqrt(12.f / a), -3.f, 3.f));
      // the band, in proportion to the speed: 100 Hz, 1 kHz and 3 kHz at 130 km/h
      const float k = u / kRefU, top = 0.4f * fs_;
      const float f0 = 100.f * k, f1 = std::min(1000.f * k, top), f2 = std::min(3000.f * k, top);
      w.aH = 1.f - std::exp(-2.f * kPi * f0 / fs_);
      w.aL1 = 1.f - std::exp(-2.f * kPi * f1 / fs_);
      w.aL2 = 1.f - std::exp(-2.f * kPi * f2 / fs_);
      // what the three filters pass of white noise (rms² 1/3, spread to fs/2)
      const float pass = f1 * f1 * f2 * f2 * kPi / (2.f * (f0 + f1) * (f1 + f2) * (f2 + f0));
      w.gain = level(u, s.dragArea) / std::sqrt(pass * (1.f / 3.f) / (0.5f * fs_));
    }
    const float x = noise();
    w.lp1 += w.aL1 * (x - w.lp1);
    w.lp2 += w.aL2 * (w.lp1 - w.lp2);
    w.hp += w.aH * (w.lp2 - w.hp);
    out_[i] = gate() * w.gain * (w.lp2 - w.hp);
  }
}

}  // namespace es
