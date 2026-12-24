#include "es/layers/Crash.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kPi = 3.14159265f;
constexpr int kLow = 11;  // tones below 500 Hz
constexpr float kHz[19] = {34, 47, 62, 84, 112, 150, 200, 262, 330, 402, 480, 610, 880, 1270, 1790, 2600, 3900, 5700, 8300};
constexpr float kLowQ = 3.5f, kMidQ = 4.f, kTopQ = 4.f;
constexpr float kShare[3] = {0.48f, 0.42f, 0.085f};  // the small buckles' energy, in the bands of the crash tests; the folds bring most of the lows
constexpr float kRate = 48000.f;     // small buckles a second while all of it folds (more than one a sample is one of their summed size)
constexpr float kFade = 0.085f;      // s: how fast what still gives thins out after a 30 mph blow,
constexpr float kSlow = 4.5f, kLast = 0.10f;  // and how much slower once only the loose parts are left, a tenth of it
constexpr float kAlpha = 1.45f;      // of the small buckles' energies, over three decades
constexpr float kFold[3] = {0.045f, 0.11f, 0.24f};  // m: a rail's fold, a wing's or bonnet's, a side's
constexpr float kPart[3] = {0.40f, 0.35f, 0.25f};   // how the folds' force is shared among them
constexpr float kThud = 3.4f, kBend = 2.6f;         // the whole body's jolt and the folds', against the small buckles
constexpr float kGiving = 45.f;      // parts a second giving way just after the blow
constexpr float kScrapeDb = -38.5f;  // (a click; there are 500 a metre)
constexpr float kScale = 0.58f;       // brings a 30 mph blow's peak to kPeakDb (tests/test_crash.cpp)
constexpr float kSmall = 110.f;       // Hz: a wavelength about twice a car's width; below it the push flows round the body
constexpr float kInside = 600.f;    // Hz: above it the body keeps the highs out of the cabin
}  // namespace

Crash::Crash(float fs) : fs_(fs) {
  for (int m = 0; m < kModes; ++m) {
    const int band = m < kLow ? 0 : m < 15 ? 1 : 2;
    const float w = 2.f * kPi * std::min(kHz[m], 0.45f * fs_) / fs_, r = std::exp(-w / (2.f * (band == 0 ? kLowQ : band == 1 ? kMidQ : kTopQ)));
    a1_[m] = 2.f * r * std::cos(w);
    a2_[m] = r * r;
    // a unit click (and its opposite two samples on, so that nothing below the tone comes through) leaves energy ~ 2 b0² / (1 - r²) in this mode: each band given its share, over its modes
    // (the top band falls as the frequency rises: contacts are not that short)
    static constexpr float kTop[4] = {0.60f, 0.27f, 0.10f, 0.03f};
    b0_[m] = 0.5f * std::sqrt(kShare[band] * (band == 2 ? kTop[m - 15] : band == 1 ? 0.25f : 1.f / kLow) * 2.f * (1.f - r * r));
    const float heard = 1.f / (1.f + std::pow(kSmall / kHz[m], 3.f));
    b0_[m] *= heard;
    in_[m] = std::min(1.f / heard, 14.f) / (1.f + std::pow(kHz[m] / kInside, 1.7f));  // inside, the panels push on a closed room: the lows whole
    push_[m] = 0.5f * (1.f - r * r) * (m & 1 ? -1.f : 1.f) * heard;  // a slow force: nothing at rest, and little below what a car is large enough to radiate
  }
}

void Crash::hush() {
  left_ = going_ = amp_ = scrape_ = f1_ = f2_ = x1_ = x2_ = out_ = cabin_ = 0.f;
  quiet_ = 1e9f;
  for (Give& g : give_) g.at = -1.f;
  for (int m = 0; m < kModes; ++m) y1_[m] = y2_[m] = 0.f;
}

void Crash::begin(float speed, float len, float amp) {
  Give* at = &give_[0];
  for (Give& g : give_) {
    if (g.at < 0.f) { at = &g; break; }
    if (g.amp < at->amp) at = &g;
  }
  if (at->at >= 0.f && at->amp > amp) return;
  at->at = 0.f; at->len = len; at->amp = amp; at->speed = speed;
  for (int k = 0; k < kFolds; ++k) { at->turn[k] = 0.f; at->size[k] = kFold[k] * (0.7f + 0.6f * unit()); at->high[k] = 0.5f + unit(); }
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
  const float dt = 1.f / fs_;
  if (b.count != seen_) {
    seen_ = b.count;
    const float amp = pa * b.speed * b.soft;
    // (a lesser one is lost in what still goes on)
    if (amp * amp > amp_ * amp_ * going_) {
      left_ = seconds(b.speed); going_ = 1.f; amp_ = amp; speed_ = b.speed;
      const float fall = -1.f / (fs_ * kFade * std::clamp(b.speed * b.soft / kAtSpeed, 0.15f, 1.5f));
      fade_ = std::exp(fall);
      last_ = std::exp(fall / kSlow);
      begin(b.speed, left_, amp);
    }
  }
  scrape_ += (b.scrape - scrape_) / (0.02f * fs_);
  float x = 0.f, force = 0.f;
  // clicks at random times; a click's energy e from p(e) ~ e^-kAlpha between 0.001 and 1
  auto click = [&](float amp) {
    static const float lo = std::pow(0.001f, 1.f - kAlpha);
    const float e = std::pow(lo + (1.f - lo) * unit(), 1.f / (1.f - kAlpha));
    x += (unit() < 0.5f ? -1.f : 1.f) * amp * std::sqrt(e);
  };
  if (going_ > 0.f) {
    if (left_ > 0.f) left_ -= dt;
    else {
      going_ *= going_ > kLast ? fade_ : last_;
      // what is left hanging gives way part by part, slower and slower
      if (unit() < kGiving * std::sqrt(going_) * dt) {
        const float u = unit();
        begin(speed_ * (0.1f + 0.35f * u), 0.04f + 0.12f * unit(), amp_ * std::sqrt(going_) * (0.4f + 0.9f * unit()));
      }
    }
    float busy = 0.3f * going_;  // how much of the metal is folding now
    for (Give& g : give_) {
      if (g.at < 0.f) continue;
      const float t = g.at / g.len;
      // the force is up in the first centimetres and gone at the end; the speed falls as a quarter of a cosine
      const float rise = std::min(g.at / 0.006f, 1.f), hold = rise * rise * (3.f - 2.f * rise) * (1.f - t * t);
      const float v = g.speed * std::max(1.f - t * t, 0.05f);
      float bend = 0.f;
      for (int k = 0; k < kFolds; ++k) {
        // each member folds a length at a time: the load climbs, then the wall buckles and it drops
        float& p = g.turn[k];
        p += v / g.size[k] * dt;
        if (p >= 1.f) { p -= std::floor(p); g.size[k] = kFold[k] * (0.7f + 0.6f * unit()); g.high[k] = 0.5f + unit(); }
        bend += kPart[k] * g.high[k] * (p < 0.8f ? p * 2.5f - 1.f : 1.f - (p - 0.8f) * 10.f);
      }
      force += g.amp * hold * (kThud + kBend * bend);
      busy += hold * (g.amp / amp_) * (g.amp / amp_) * (1.f + 0.5f * bend);
      g.at += dt;
      if (g.at >= g.len) g.at = -1.f;
    }
    // (as it settles the buckles grow smaller as well as fewer: fewer alone was heard as crackles)
    busy = std::max(busy, 0.f);
    const float few = std::pow(busy, 0.3f), n = kRate * few * dt, size = amp_ * std::sqrt(busy / std::max(few, 1e-6f));
    if (n >= 1.f) click(size * std::sqrt(n)); else if (unit() < n) click(size);
    if (going_ < 1e-4f) going_ = 0.f;
    quiet_ = 0.f;
  }
  if (scrape_ > 0.3f) {  // (a click every 2 mm or so of wall)
    static const float under = std::pow(10.f, kScrapeDb / 20.f);
    if (unit() < scrape_ * 500.f / fs_) click(pa * scrape_ * under);
    quiet_ = 0.f;
  }
  if (quiet_ > 1.f) { out_ = cabin_ = 0.f; return; }
  quiet_ += dt;
  const float df = force - f2_, dx = x - x2_;
  x2_ = x1_; x1_ = x;
  f2_ = f1_; f1_ = force;
  float sum = 0.f, inside = 0.f;
  for (int m = 0; m < kModes; ++m) {
    const float y = b0_[m] * dx + push_[m] * df + a1_[m] * y1_[m] - a2_[m] * y2_[m];
    y2_[m] = y1_[m];
    y1_[m] = std::fabs(y) < 1e-12f ? 0.f : y;
    sum += y;
    inside += in_[m] * y;
  }
  out_ = sum;
  cabin_ = inside;
}

}  // namespace es
