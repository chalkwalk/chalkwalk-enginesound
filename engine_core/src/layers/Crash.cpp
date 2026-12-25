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
constexpr float kBagSense = 0.012f, kBagFill = 0.025f;  // s: from the blow to the gas, and until it is full (race/sim/Airbag.h)
constexpr float kBagPa = 2800.f;      // the cabin's air pressed by the bag, none leaking
constexpr float kBagLeak = 0.08f;     // s: out through the car's vents (a prior)
constexpr float kBagHiss = 350.f, kBagLast = 0.030f;  // Pa (145 dB, as loud as the crash) and s: the gas (priors)
constexpr float kGlassHz[2] = {4600.f, 6500.f}, kGlassQ[2] = {1.8f, 1.8f};  // the break's band, the crumbs' (their widths: priors)
constexpr float kStrainJ = 22000.f * 0.004f * Crash::kPane, kFallJ = 2500.f * 0.004f * Crash::kPane * 9.81f * 0.9f;  // 4 mm of glass, falling 0.9 m
constexpr float kBreakTau = 0.125f / 4.6f;  // s: 20 dB down in the time between the two patents' panes
constexpr float kFallAt = 0.36f, kFallWide = 0.13f;  // s: 0.6 to 0.9 m down, some of it by way of the door
constexpr float kSteamTau = 1.2f, kSteamKg = 0.08f, kSteamMs = 470.f, kBonnetDb = 12.f, kSpitPa = 0.025f;  // s, kg, m/s; 62 dB
constexpr float kSteamIn = 0.04f;   // into the cabin: 28 dB down, as the body keeps out what lies near 5 kHz (a prior)
constexpr float kGlassFrom = 0.6f;   // m: the driver's ears to a window
constexpr float kCrumbs = 7000.f;    // of 7 mm in a window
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
  // the hiss lies about 0.2 U / D, 8 kHz from a hole of a square centimetre: between these two corners; its loudness made one
  stLp_ = 1.f - std::exp(-2.f * kPi * std::min(9000.f, 0.4f * fs_) / fs_);
  stHp_ = std::exp(-2.f * kPi * 1500.f / fs_);
  {
    double e = 0.;
    float lp = 0.f, last = 0.f, hp = 0.f;
    for (int i = 0; i < 2000; ++i) { lp += stLp_ * ((i == 0 ? 1.f : 0.f) - lp); hp = stHp_ * (hp + lp - last); last = lp; e += double(hp) * hp; }
    stGain_ = float(1. / std::sqrt(e));
  }
  for (int k = 0; k < 2; ++k) {  // (a unit click leaves unit energy)
    const float w = 2.f * kPi * std::min(kGlassHz[k], 0.4f * fs_) / fs_, r = std::exp(-w / (2.f * kGlassQ[k])), r2 = r * r;
    ga_[k][0] = 2.f * r * std::cos(w);
    ga_[k][1] = r2;
    gb_[k] = std::sqrt((1.f - r2) * (1.f - 2.f * r2 * std::cos(2.f * w) + r2 * r2) / (1.f + r2));
  }
}

void Crash::hush() {
  for (Shatter& s : shatter_) s.at = -1.f;
  for (auto& y : gy_) y[0] = y[1] = 0.f;
  left_ = going_ = amp_ = scrape_ = f1_ = f2_ = x1_ = x2_ = out_ = cabin_ = 0.f;
  quiet_ = 1e9f;
  bagAt_ = -1.f;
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

void Crash::shatter(bool cracks, float in) {
  Shatter* at = &shatter_[0];
  for (Shatter& s : shatter_) { if (s.at == -1.f) { at = &s; break; } if (s.at > at->at) at = &s; }  // (the oldest gives way)
  *at = {-1e-6f - in, cracks};
  if (at->at == -1.f) at->at = -0.999f;
}

float Crash::hiss(float since) {
  if (since < 0.f || since > 150.f) { st_[0] = st_[1] = st_[2] = 0.f; return 0.f; }
  auto chance = [&] { steamRng_ = steamRng_ * 1664525u + 1013904223u; return float(steamRng_ >> 8) * (1.f / 16777216.f); };
  static const float first = std::sqrt(2e-4f * 0.5f * kSteamKg / kSteamTau * kSteamMs * kSteamMs * 415.f / (2.f * kPi)) * std::pow(10.f, -kBonnetDb / 20.f);
  float x = 0.f;
  if (since < 8.f * kSteamTau) x = first * std::min(since / 0.01f, 1.f) * std::exp(-2.f * since / kSteamTau) * 1.7320508f * (2.f * chance() - 1.f);
  const float odds = 1500.f / fs_;  // spits a second
  if (chance() < odds) x += (chance() < 0.5f ? -1.f : 1.f) * kSpitPa * std::exp(-since / 40.f) * 1.7320508f * chance() / std::sqrt(odds);
  st_[0] += stLp_ * (x - st_[0]);
  st_[2] = stHp_ * (st_[2] + st_[0] - st_[1]);
  st_[1] = st_[0];
  return stGain_ * st_[2];
}

float Crash::glass() {
  const float dt = 1.f / fs_;
  static const float toPa2 = 415.f / (2.f * kPi);  // W into the half space over the road, to Pa² at 1 m
  float x[2] = {0.f, 0.f};
  bool any = false;
  auto chance = [&] { glassRng_ = glassRng_ * 1664525u + 1013904223u; return float(glassRng_ >> 8) * (1.f / 16777216.f); };
  // clicks at random times, a power law's again over two decades, that carry so much energy a second
  auto clicks = [&](float pa2, float rate) {
    const float n = rate * dt;
    if (n < 1e-5f || (n < 1.f && chance() >= n)) return 0.f;
    static const float lo = std::pow(0.01f, 1.f - kAlpha), mean = [] {
      const float a = 1.f - kAlpha, b = 2.f - kAlpha;
      return a / b * (1.f - std::pow(0.01f, b)) / (1.f - std::pow(0.01f, a));
    }();
    const float e = std::pow(lo + (1.f - lo) * chance(), 1.f / (1.f - kAlpha)) / mean;
    return (chance() < 0.5f ? -1.f : 1.f) * std::sqrt(pa2 / std::min(n, 1.f) * e);
  };
  for (Shatter& s : shatter_) {
    if (s.at == -1.f) continue;
    any = true;
    s.at += dt;
    if (s.at < 0.f) continue;
    const float t = s.at;
    if (s.cracks) {
      x[0] += clicks(0.25f * 1e-3f * kStrainJ / kBreakTau * std::exp(-t / kBreakTau) * toPa2, 1500.f * std::exp(-t / 0.02f));  // (the snaps thin out)
      if (t > 0.3f) s.at = -1.f;
      continue;
    }
    if (t < 10.f * kBreakTau) x[0] += clicks(1e-3f * kStrainJ / kBreakTau * std::exp(-t / kBreakTau) * toPa2, 2.f * kCrumbs / 0.125f);
    // they land about when a fall takes, the last by way of the seat and sill
    const float u = (t - kFallAt) / (t < kFallAt ? kFallWide : 2.f * kFallWide), land = std::exp(-0.5f * u * u) / (1.5f * kFallWide * std::sqrt(2.f * kPi));
    x[1] += clicks(1e-4f * kFallJ * land * toPa2, kCrumbs * land);
    if (t > 1.6f) s.at = -1.f;
  }
  if (!any && std::fabs(gy_[0][0]) + std::fabs(gy_[1][0]) < 1e-9f) return 0.f;
  float sum = 0.f;
  for (int k = 0; k < 2; ++k) {
    const float y = gb_[k] * x[k] + ga_[k][0] * gy_[k][0] - ga_[k][1] * gy_[k][1];
    gy_[k][1] = gy_[k][0];
    gy_[k][0] = std::fabs(y) < 1e-12f ? 0.f : y;
    sum += y;
  }
  return sum;
}

float Crash::bag() {
  const float dt = 1.f / fs_, t = bagAt_ - kBagSense;
  bagAt_ += dt;
  if (t < 0.f) return 0.f;
  if (t > 1.f) { bagAt_ = -1.f; return 0.f; }
  const float x = t / kBagFill;
  room_ += (x < 1.f ? 6.f * x * (1.f - x) / kBagFill * kBagPa : 0.f) * dt - room_ * dt / kBagLeak;
  // the cover tears and the gas is at its loudest at once; it dies away once the bag is full
  const float loud = kBagHiss * std::min(t / 0.0005f, 1.f) * (x < 1.f ? 1.f : std::exp(-(t - kBagFill) / kBagLast));
  static const float soft = 1.f - std::exp(-2.f * kPi * 3000.f / fs_);
  hiss_ += soft * (2.f * unit() - 1.f - hiss_);
  hiss2_ += soft * (hiss_ - hiss2_);
  float y = room_ + 2.2f * loud * hiss2_;
  static const float w = std::exp(-2.f * kPi * 40.f / fs_);
  for (int k = 0; k < 2; ++k) {  // (two poles at 40 Hz)
    const float in = y;
    y = w * (hp_[2 * k + 1] + in - hp_[2 * k]);
    hp_[2 * k] = in; hp_[2 * k + 1] = y;
  }
  return y;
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
  if (!started_) { started_ = true; seen_ = b.count; bagWas_ = b.bag; panes_ = b.panes; cracks_ = b.cracks; }  // (a new engine's layer does not replay the last blow)
  static const float pa = 20e-6f * std::pow(10.f, kPeakDb / 20.f) * kScale / kAtSpeed;  // Pa per m/s
  if (b.count < seen_) { seen_ = b.count; hush(); }  // (a car started afresh)
  if (b.bag && !bagWas_ && bagAt_ < 0.f) { bagAt_ = 0.f; room_ = hiss_ = hiss2_ = 0.f; std::fill(hp_, hp_ + 4, 0.f); }
  bagWas_ = b.bag;
  const float bang = bagAt_ >= 0.f ? bag() : 0.f;
  // (several windows at one blow: 8 ms from each to the next, a prior)
  for (int k = b.panes - panes_, i = 0; k > 0; --k, ++i) shatter(false, 0.008f * float(i));
  if (b.cracks > cracks_) shatter(true, 0.f);
  panes_ = b.panes; cracks_ = b.cracks;
  const float glassy = glass(), steamy = hiss(b.steam);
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
  if (quiet_ > 1.f) { out_ = glassy + steamy; cabin_ = bang + glassy / kGlassFrom + kSteamIn * steamy; return; }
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
  out_ = sum + glassy + steamy;
  cabin_ = inside + bang + glassy / kGlassFrom + kSteamIn * steamy;
}

}  // namespace es
