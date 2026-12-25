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
// A kerb, over smooth asphalt, dB per octave: the sine strips of es/Ridges.h were 5-7 dB louder from 250 Hz to 1 kHz
// besides their tones, and 11-14 above; those were milled into the road, so a painted kerb is given 6 there (prior).
constexpr float kKerb[8] = {0.f, 0.f, 5.f, 5.f, 4.f, 6.f, 6.f, 6.f};
// Packed snow under a winter tyre, over dry asphalt, dB per octave: a car passing at 40 km/h, Fig. 4a of Shimoda, Ishibashi and Oshima,
// J. Japanese Soc. Snow and Ice 43(3), 1981, read off by eye: nothing below 200 Hz, most at 1 kHz. (Its engine was running, so the tyres
// alone may lose more. With spikes the two sounded alike on snow, inside the car: its Fig. 5.) Carried to other speeds as it is, and
// taken for deep snow too (priors).
constexpr float kSnow[8] = {0.f, 0.f, -5.f, -12.f, -18.f, -14.f, -11.f, -8.f};
// Sand and mud: no measurement found. Priors: both give under the tread, so no slap and no air pumped; the carcass over uneven ground stays,
// and sand's grains hiss. Bare rock: a rough surface's 4 dB(A) over a smooth one (TRL LR 601, 1973), most of it below 1 kHz.
constexpr float kSand[8] = {5.f, 5.f, 3.f, 0.f, -8.f, -12.f, -8.f, -4.f};
constexpr float kMud[8] = {3.f, 3.f, 0.f, -4.f, -12.f, -16.f, -16.f, -16.f};
constexpr float kRock[8] = {6.f, 6.f, 6.f, 5.f, 4.f, 3.5f, 3.f, 3.f};
// Water on it, a standing film: splash above 600-1000 Hz, 10-20 dB in those bands; 8, 10 and 15 dB(A) in all by three
// authors, none by a fourth (reviewed in TRL LR 601, 1973). Here 8 at 70 km/h, and rising 8 dB less per tenfold speed than the
// dry road's (that report's own lorry tyres: 26 against 34). The split between bands, and in proportion to the film, are priors.
constexpr float kWet[8] = {0.f, 0.f, 0.f, 2.f, 5.f, 10.f, 16.f, 18.f};
constexpr float kWetSlope = -8.f;
constexpr float kStonesPerM = 30.f, kStoneS = 0.0015f;  // stones struck per metre and wheel, and a click's decay (priors)
constexpr int kEvery = 32;  // samples between level updates
}  // namespace

float Rolling::ridgeDb(float v, float height) {
  // measured 88 dB at 7.6 m at 27 m/s from two wheels, so 103 at 1 m from one; beside the tyre it rose about as v^4 from
  // 9 to 27 m/s, as a pumped volume does. Past that carried on as the road's own roar (prior)
  constexpr float at = 26.8f;
  const float d = std::log10(std::max(v, 0.1f) / at);
  return 102.6f + (d < 0.f ? 40.f : 30.f) * d + 20.f * std::log10(std::max(height, 1e-6f) / Ridges::kMeasuredHeight);
}

float Rolling::powerDb(int b, float v, int surface, float wet) {
  const float lg = std::log10(std::max(v, 0.1f) * 3.6f / 70.f);
  const float splash = (surface <= 1 || surface == 8) && wet > 0.f && kWet[b] > 0.f ? wet * std::max(kWet[b] + kWetSlope * lg, 0.f) : 0.f;
  return kA[b] + kB[b] * lg + splash + (surface == 8 ? kRock[b] : surface == 7 ? kMud[b] : surface == 6 ? kSand[b] : surface == 1 ? kKerb[b] : surface == 5 ? kSnow[b] : surface == 4 ? kBonded[b] : surface == 3 ? kGravel[b] : surface == 2 ? kGrass[b] : 0.f);
}

Rolling::Rolling(float fs) : fs_(fs), stoneDecay_(std::exp(-1.f / (kStoneS * fs))) {
  for (int i = 0; i < 4; ++i) w_[i].ridges.turn = Ridges::start(i);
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
        const float g = unit_[b] * 2e-5f * std::pow(10.f, (powerDb(b, v_, t.surface, t.wet) - 6.02f - 8.f) / 20.f);
        w.g[b] += 0.1f * (g - w.g[b]);  // ~7 ms from one surface to the next
      }
    if (set) {
      const float g = t.ridgeHeight > 0.f ? 2e-5f * std::pow(10.f, ridgeDb(v_, t.ridgeHeight) / 20.f) : 0.f;
      w.tone += 0.1f * (g - w.tone);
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
    if (w.tone > 1e-5f) {  // (its second 4 dB down at 7.6 m, its third 13)
      w.ridges.roll(v_, t.ridgePitch, fs_);
      y += w.tone * w.ridges.tone(0.63f, 0.22f, 0.1f);
    }
    out_[i] = gate() * w.on * y;
  }
}

}  // namespace es
