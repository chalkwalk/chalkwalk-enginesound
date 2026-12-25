#include "es/layers/Structure.h"
#include "es/layers/Combustion.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kPi = 3.14159265f;
// Pressure at the ear per newton on the body, 55 dB re 20 uPa/N: a prior (the usual design target for a
// saloon, from memory; the papers found give the method and not the number)
constexpr float kPaPerN = 0.0112f;
constexpr float kOpenDb = -10.f;      // no roof, no closed volume to press on (prior)
constexpr float kBounceHz = 10.f, kRollHz = 12.f;  // the engine on road mounts: rigid-body modes at 6-15 Hz (prior)
// 1/20 of critical. Above resonance it passes 0.1·f0/f beside the spring's (f0/f)², which makes the mount
// about twice as stiff at 200 Hz as at rest, as rubber is (prior)
constexpr float kZeta = 0.05f;
constexpr float kSpan = 0.6f;         // m between the mounts that hold the torque (prior)
// The road: structure-borne sound at the driver's ear, a minivan with its two rear wheels on rough-road
// rollers at 80 km/h (Fig. 2 of par.nsf.gov/servlets/purl/10060455, 30-300 Hz, read off by eye and summed
// by octaves without the A-weighting: 62, 66, 69, 55 dB). Here for one wheel, so 3 dB less.
constexpr float kRoad[Structure::kBands] = {59.f, 63.f, 66.f, 52.f};
// With speed: a saloon's tyre-road sound at the driver's head went from 47 to 57 dB(A) between 20 and
// 100 km/h (Archives of Acoustics 44(2), 2019, table 8): 13 lg v. (ISO 8608's road slope alone gives 10)
constexpr float kPerDecade = 13.f;
// Surfaces against those rollers (priors). ISO 8608's classes are 6 dB apart: the rollers taken as a class C
// road, a track as A to B, loose gravel as D; grass as rough in the long waves, damped in the short.
// Glued gravel is rough as the loose is, level in the long waves but unyielding under the tread.
constexpr float kTarmac = -9.f;
constexpr float kKerb = 1.f;  // 10 dB over the road beside them, from 125 to 800 Hz (Ridges.h's figures), besides their tones
constexpr float kGravel[Structure::kBands] = {6.f, 6.f, 4.f, 2.f}, kGrass[Structure::kBands] = {4.f, 1.f, -8.f, -13.f},
                kBonded[Structure::kBands] = {4.f, 6.f, 6.f, 5.f};
// Packed snow: inside the car nothing is lost below 200 Hz, and some 8 dB above (the paper of Rolling.cpp's kSnow, Fig. 5)
constexpr float kSnowHigh = -8.f;
constexpr int kEvery = 32;
}  // namespace

float Structure::roadDb(int b, float v, int surface) {
  const float s = surface == 5 ? kTarmac + (b == 3 ? kSnowHigh : 0.f) : surface == 4 ? kBonded[b] : surface == 3 ? kGravel[b] : surface == 2 ? kGrass[b] : surface == 1 && b >= 2 ? kKerb : kTarmac;
  return kRoad[b] + s + kPerDecade * std::log10(std::max(v, 0.1f) * 3.6f / 80.f);
}

float Structure::ridgeDb(float height) {
  // 105 dB at 27 m/s in the middle of three saloons, from two wheels; and in the one driven at 9, 18 and 27 m/s much the same at each
  return 102.f + 20.f * std::log10(std::max(height, 1e-6f) / Ridges::kMeasuredHeight);
}

void Structure::Mount::set(float hz, float fs) {
  const float w = std::tan(kPi * hz / fs), c = 2.f * kZeta * w, n = 1.f / (1.f + c + w * w);
  b0 = (w * w + c) * n; b1 = 2.f * w * w * n; b2 = (w * w - c) * n;
  a1 = 2.f * (w * w - 1.f) * n; a2 = (1.f - c + w * w) * n;
}

Structure::Structure(const EngineSpec&, float fs, const Combustion* src) : src_(src), fs_(fs) {
  setCar(1.f, 1.f, true);
  for (int i = 0; i < 4; ++i) ridges_[i].turn = Ridges::start(i);
  hp_ = std::exp(-2.f * kPi * 30.f / fs_);
  lp_ = 1.f - std::exp(-2.f * kPi * 500.f / fs_);
  for (int b = 0; b < kBands; ++b) {
    const float w = 2.f * kPi * 31.25f * float(1 << b) / fs_, al = std::sin(w) / (2.f * 1.8f);  // (narrow enough to keep 125 Hz's skirt under 250)
    b0_[b] = al / (1.f + al);
    a1_[b] = -2.f * std::cos(w) / (1.f + al);
    a2_[b] = (1.f - al) / (1.f + al);
    // the rms of three of them in a row on the noise below (rms² 1/3): the sum over a click's ring
    double y[3][2] = {}, x1 = 0, x2 = 0, e = 0;
    for (int i = 0; i < int(fs_); ++i) {
      double in = i == 0 ? 1.0 : 0.0, in2 = x2;
      x2 = x1; x1 = in;
      for (auto& p : y) {
        const double u = b0_[b] * (in - in2) - a1_[b] * p[0] - a2_[b] * p[1];
        in = u; in2 = p[1];
        p[1] = p[0]; p[0] = u;
      }
      e += in * in;
    }
    unit_[b] = float(std::sqrt(3.0 / e));
  }
}

void Structure::setCar(float mounts, float bushes, bool closed) {
  if (mounts != mounts_) {
    const float s = std::sqrt(std::max(mounts, 0.1f));
    up_.set(kBounceHz * s, fs_); side_.set(kBounceHz * s, fs_); roll_.set(kRollHz * s, fs_);
    mounts_ = mounts;
  }
  bushes_ = bushes;
  body_ = closed ? 1.f : std::pow(10.f, kOpenDb / 20.f);
}

void Structure::pre(const EngineState& s, Network&) {
  float p = 0;
  if (src_) {
    // (upright, sideways and the pair that holds the torque: three paths, added as they come)
    const float n = up_.run(src_->shakeUp()) + side_.run(src_->shakeSide()) + roll_.run(src_->crankTorque() / kSpan);
    hy_ = hp_ * (hy_ + n - hx_); hx_ = n;
    ly_ += lp_ * (hy_ - ly_);
    p = kPaPerN * ly_;
  }
  if (tick_ == 0) {
    for (int b = 0; b < kBands; ++b) {
      float e = 0;
      for (const TyreContact& t : s.tyres)
        if (t.load > 0.f && t.rollSpeed > 0.3f) e += std::pow(10.f, roadDb(b, t.rollSpeed, t.surface) / 10.f);
      g_[b] += 0.05f * (unit_[b] * 2e-5f * std::sqrt(e) - g_[b]);  // ~13 ms
    }
  }
  if (tick_ == 0)
    for (int i = 0; i < 4; ++i) {
      const TyreContact& t = s.tyres[i];
      const bool on = t.load > 0.f && t.rollSpeed > 0.3f && t.ridgeHeight > 0.f;
      tone_[i] += 0.05f * ((on ? 2e-5f * std::pow(10.f, ridgeDb(t.ridgeHeight) / 20.f) : 0.f) - tone_[i]);
    }
  tick_ = (tick_ + 1) % kEvery;
  for (int i = 0; i < 4; ++i)
    if (tone_[i] > 1e-5f) {  // (the overtones 17, 21 and 21 dB down)
      ridges_[i].roll(s.tyres[i].rollSpeed, s.tyres[i].ridgePitch, fs_);
      p += bushes_ * tone_[i] * ridges_[i].tone(0.14f, 0.09f, 0.09f);
    }
  for (int b = 0; b < kBands; ++b) {
    rng_ = rng_ * 1664525u + 1013904223u;
    const float x = float(int32_t(rng_)) * (1.f / 2147483648.f);
    float in = x, in2 = x_[b][1];
    for (auto& stage : y_) {
      float(&q)[2] = stage[b];
      const float u = b0_[b] * (in - in2) - a1_[b] * q[0] - a2_[b] * q[1];
      in = u; in2 = q[1];
      q[1] = q[0]; q[0] = u;
    }
    x_[b][1] = x_[b][0]; x_[b][0] = x;
    p += bushes_ * g_[b] * in;
  }
  out_ = body_ * p;
}

}  // namespace es
