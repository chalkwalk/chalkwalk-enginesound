#include "es/layers/Crash.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kPi = 3.14159265f;
constexpr float kHz[12] = {62, 118, 215, 390, 610, 880, 1270, 1790, 2600, 3900, 5700, 8300};
constexpr float kQ[3] = {5.f, 11.f, 16.f};
constexpr float kShare[3] = {0.39f, 0.37f, 0.24f};  // (0.51, 0.30, 0.19 once the tones' skirts have run into one another's bands)
constexpr float kRate = 6000.f;      // clicks a second while the metal folds
constexpr float kFade = 0.45f;       // s: how fast they thin out after a 30 mph blow
constexpr float kAlpha = 1.45f;       // of the clicks' energies, over three decades
constexpr float kScrapeDb = -38.5f;  // (a click; there are 500 a metre)
constexpr float kScale = 2.7f;       // brings a 30 mph blow's peak to kPeakDb (tests/test_crash.cpp)
}  // namespace

Crash::Crash(float fs) : fs_(fs) {
  for (int m = 0; m < kModes; ++m) {
    const int band = m / 4;
    const float w = 2.f * kPi * std::min(kHz[m], 0.45f * fs_) / fs_, r = std::exp(-w / (2.f * kQ[band]));
    a1_[m] = 2.f * r * std::cos(w);
    a2_[m] = r * r;
    // a unit click leaves energy ~ b0² / (2 (1 - r²) sin² w) in this mode: each band given its share, over its four modes
    // (the top band falls as the frequency rises: contacts are not that short)
    static constexpr float kTop[4] = {0.60f, 0.27f, 0.10f, 0.03f};
    b0_[m] = std::sin(w) * std::sqrt(kShare[band] * (band == 2 ? kTop[m - 8] : 0.25f) * 2.f * (1.f - r * r));
  }
}

// Campbell's line for the crush, as the damage has it (Damage.h crushFor); a knock too slow to dent gives a centimetre
float Crash::seconds(float v) {
  const float d = std::clamp(0.057f * (v - 2.2f), 0.01f, 0.8f);
  return std::clamp(2.f * d / std::max(v, 0.5f), 0.015f, 0.12f);
}

float Crash::unit() {
  rng_ = rng_ * 1664525u + 1013904223u;
  return float(rng_ >> 8) * (1.f / 16777216.f);
}

void Crash::next(const Blow& b) {
  if (!started_) { started_ = true; seen_ = b.count; }  // (a new engine's layer does not replay the last blow)
  static const float pa = 20e-6f * std::pow(10.f, kPeakDb / 20.f) * kScale / kAtSpeed;  // Pa per m/s
  if (b.count < seen_) { seen_ = b.count; hush(); }  // (a car started afresh)
  if (b.count != seen_) {
    seen_ = b.count;
    const float len = seconds(b.speed), amp = pa * b.speed * b.soft;
    // (a lesser one is lost in what still goes on)
    if (amp * amp * kRate > amp_ * amp_ * rate_) {
      left_ = len; rate_ = kRate; amp_ = amp;
      fade_ = std::exp(-1.f / (fs_ * kFade * std::clamp(b.speed * b.soft / kAtSpeed, 0.03f, 1.3f)));
    }
  }
  scrape_ += (b.scrape - scrape_) / (0.02f * fs_);
  float x = 0.f;
  // clicks at random times; a click's energy e from p(e) ~ e^-kAlpha between 0.001 and 1
  auto click = [&](float amp) {
    static const float lo = std::pow(0.001f, 1.f - kAlpha);
    const float e = std::pow(lo + (1.f - lo) * unit(), 1.f / (1.f - kAlpha));
    x += (unit() < 0.5f ? -1.f : 1.f) * amp * std::sqrt(e);
  };
  if (rate_ > 0.f) {
    if (left_ > 0.f) left_ -= 1.f / fs_;
    else rate_ *= fade_;
    if (unit() < rate_ / fs_) click(amp_);
    if (rate_ < 1.f) rate_ = 0.f;
    quiet_ = 0.f;
  }
  if (scrape_ > 0.3f) {  // (a click every 2 mm or so of wall)
    static const float under = std::pow(10.f, kScrapeDb / 20.f);
    if (unit() < scrape_ * 500.f / fs_) click(pa * scrape_ * under);
    quiet_ = 0.f;
  }
  if (quiet_ > 1.f) { out_ = 0.f; return; }
  quiet_ += 1.f / fs_;
  float sum = 0.f;
  for (int m = 0; m < kModes; ++m) {
    const float y = b0_[m] * x + a1_[m] * y1_[m] - a2_[m] * y2_[m];
    y2_[m] = y1_[m];
    y1_[m] = std::fabs(y) < 1e-12f ? 0.f : y;
    sum += y;
  }
  out_ = sum;
}

}  // namespace es
