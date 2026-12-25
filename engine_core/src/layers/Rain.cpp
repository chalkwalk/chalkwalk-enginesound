#include "es/layers/Rain.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kPi = 3.14159265f, kRhoC = 1.2f * 343.f;
constexpr float kAbsorb = 1.6f;                      // m² of the cabin's (prior)
constexpr float kSweepPa = 2e-3f, kFlipPa = 1.2e-2f;  // 40 and 56 dB: priors
constexpr float kRing = 0.25f;
float fall(float mm) { return 9.65f - 10.3f * std::exp(-0.6f * mm); }
}  // namespace

Rain::Rain(float fs) : fs_(fs) {
  // the sizes at 6 mm/h, by how many land
  constexpr int kFine = 400;
  float sum[kFine + 1] = {};
  const float slope = 4.1f * std::pow(6.f, -0.21f), step = 5.f / kFine;
  for (int i = 0; i < kFine; ++i) {
    const float d = 1.f + (float(i) + 0.5f) * step;
    sum[i + 1] = sum[i] + 8000.f * std::exp(-slope * d) * fall(d) * step;
  }
  perM2_ = sum[kFine];
  for (int k = 0, i = 0; k < kSizes; ++k) {
    while (i < kFine - 1 && sum[i + 1] < perM2_ * (float(k) + 0.5f) / kSizes) ++i;
    size_[k] = (1.f + (float(i) + 0.5f) * step) * 1e-3f;
  }
  build(roof_, 1.8f, 7.5f, 6.6f, 0.10f, 17000.f, 6.f, true);
  build(screen_, 0.8f, 12.5f, 200.f, 0.15f, 3500.f, 4.f, false);
}

float Rain::unit() {
  rng_ = rng_ * 1664525u + 1013904223u;
  return float(rng_ >> 8) * (1.f / 16777216.f);
}

void Rain::build(Panel& p, float area, float mass, float stiffness, float loss, float fc, float edge, bool lined) {
  p.area = area;
  const float lo = 60.f, ratio = std::pow(std::min(9000.f, 0.42f * fs_) / lo, 1.f / float(kBands - 1)), q = 0.9f / (ratio - 1.f);
  float at[kBands], gain[kBands];
  for (int i = 0; i < kBands; ++i) {
    const float f = lo * std::pow(ratio, float(i));
    // how well it radiates: from its edges below the coincidence, all of it above
    const float x = f / fc;
    const float s = x < 1.f ? std::min(1.5f, edge / area * 343.f / fc / (kPi * kPi) * std::sqrt(x) * 2.f / (1.f - std::min(x, 0.98f)))
                            : 1.f / std::sqrt(std::max(1.f - 1.f / x, 0.1f));
    const float mobility = 1.f / (8.f * std::sqrt(stiffness * mass));
    float t = 4.f * kRhoC / kAbsorb * kRhoC * s * mobility / (2.f * kPi * f * loss * mass);  // Pa² a N²
    if (lined) t *= std::pow(10.f, -0.1f * 3.4f * std::max(std::log2(f / 125.f), 0.f));  // the lining, 3.4 dB an octave (a prior)
    at[i] = f;
    gain[i] = std::sqrt(t);
  }
  for (int i = 0; i < kBands; ++i) {
    // (what the neighbours add there)
    float all = 0.f;
    for (int j = 0; j < kBands; ++j) { const float d = q * (at[i] / at[j] - at[j] / at[i]); all += 1.f / (1.f + d * d); }
    const float w = 2.f * kPi * at[i] / fs_, r = std::exp(-0.5f * w / q);
    p.a1[i] = 2.f * r * std::cos(w);
    p.a2[i] = -r * r;
    // (x[n] - x[n-2]: a band pass; one at its middle)
    p.b[i] = gain[i] / std::sqrt(all) * 0.5f * (1.f - r * r) * ((i * 7 / 3) % 2 ? -1.f : 1.f);
  }
}

float Rain::strike(Panel& p, float rate, float speed) {
  for (float left = rate / fs_; left > 0.f; left -= 1.f) {
    if (unit() >= left) continue;
    const float d = size_[std::min(int(unit() * kSizes), kSizes - 1)];
    const float v = speed > 0.f ? speed * fall(d * 1e3f) / 6.5f : fall(d * 1e3f);
    const int kind = d < 1.4e-3f ? 0 : d < 2.2e-3f ? 1 : 2;
    const float momentum = 1000.f * kPi / 6.f * d * d * d * v;
    static constexpr float kTypical[kKinds] = {1.2e-3f, 1.75e-3f, 2.7e-3f};
    const float die = 0.58f * kTypical[kind] / (speed > 0.f ? speed : 6.5f);
    p.push[kind] += momentum * fs_ * (1.f - std::exp(-1.f / (die * fs_)));
  }
  float x = 0.f;
  const float v = speed > 0.f ? speed : 6.5f;
  static constexpr float kRate[kKinds] = {1.f / (0.58f * 1.2e-3f), 1.f / (0.58f * 1.75e-3f), 1.f / (0.58f * 2.7e-3f)};
  for (int k = 0; k < kKinds; ++k) {
    x += p.push[k];
    // (e^-u, near enough)
    const float u = kRate[k] * v / fs_;
    p.push[k] *= 1.f / (1.f + u * (1.f + u * (0.5f + u * 0.1666667f)));
  }
  const float in = x - p.x2;
  p.x2 = p.x1;
  p.x1 = x;
  float y = 0.f;
  for (int i = 0; i < kBands; ++i) {
    const float o = p.a1[i] * p.y1[i] + p.a2[i] * p.y2[i] + p.b[i] * in;
    p.y2[i] = p.y1[i];
    p.y1[i] = o;
    y += o;
  }
  return y;
}

void Rain::next(const RainOnCar& r) {
  if (r.mmH > 0.f) left_ = kRing;
  const float turn = r.wiper;
  float wipers = 0.f;
  if (turn != 0.f || flip_ < 0.2f || std::fabs(wipe_) > 1e-4f) {
    wipe_ += (turn - wipe_) / (0.01f * fs_);
    // the blade flips over as it turns back
    if (turn * side_ < 0.f) flip_ = 0.f;
    if (turn != 0.f) side_ = turn;
    const float a = 2.f * kPi * 450.f / fs_;
    wiperLp_ += a * (2.f * unit() - 1.f - wiperLp_);
    wiperLp2_ += a * (wiperLp_ - wiperLp2_);
    wipers = kSweepPa * std::min(std::fabs(wipe_) / 3.f, 1.5f) * wiperLp2_ * 14.f;
    if (flip_ < 0.2f) {
      const float w = 2.f * kPi * flip_;
      wipers += kFlipPa * (1.f - std::exp(-flip_ / 0.002f)) * std::exp(-flip_ / 0.022f) *
                (0.5f * std::sin(w * 120.f) + 0.6f * std::sin(w * 300.f) + 0.3f * std::sin(w * 500.f));
      flip_ += 1.f / fs_;
    }
  }
  if (left_ <= 0.f) { cabin_ = wipers; out_ = 0.f; return; }
  left_ -= 1.f / fs_;
  const float share = r.mmH / 6.f * perM2_;
  const float roof = strike(roof_, share * roof_.area, 0.f);
  const float glass = strike(screen_, share * screen_.area * r.onScreen / 6.5f, std::max(r.onScreen, 1.f));
  cabin_ = roof + glass + wipers;
  out_ = 0.35f * roof + 0.18f * glass;  // the same power, sent out over a sphere of 1 m (the roof without its lining)
}

}  // namespace es
