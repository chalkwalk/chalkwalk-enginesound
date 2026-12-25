#include "es/layers/Block.h"
#include "es/layers/Combustion.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <random>

namespace es {
namespace {
constexpr float kAtm = 101325.f;
constexpr int kModes = 16;
constexpr float kQ = 20.f;  // loss factor ~0.05: cast structure with joints, oil, gaskets
// What each mode radiates (dB), so that the pressure at 1 m over that in a cylinder is, within 3 dB a third octave from 400 Hz
// to 5 kHz, the mean of five aluminium fours of 1.6-2.0 L: H. Stoffels, "Noise and Vibration Characteristics of Dual-Combustion-
// Mode Gasoline-Direct-Injection Engines", Cambridge, fig. 3.51 (read off the plot). At the frequencies of a 2 L engine.
constexpr float kOutHz[6] = {450.f, 800.f, 1250.f, 1600.f, 2500.f, 3500.f}, kOutDb[6] = {-11.f, -12.f, -9.5f, -2.f, 0.5f, -0.5f};
constexpr float kKnockDb[6] = {8.f, 10.f, 0.f, 0.f, -4.f, 7.f};
float along(const float* kOutDb, float hz) {
  if (hz <= kOutHz[0]) return kOutDb[0];
  for (int k = 1; k < 6; ++k)
    if (hz < kOutHz[k]) return kOutDb[k - 1] + (kOutDb[k] - kOutDb[k - 1]) * std::log(hz / kOutHz[k - 1]) / std::log(kOutHz[k] / kOutHz[k - 1]);
  return kOutDb[5];
}
// Knocks. A force inside the engine is heard at about 0.002 Pa/N from 500 Hz to 4 kHz (the same work, fig. 3.53), by the same
// modes without the weights above. A piston crosses 40 um of clearance (a prior) under a side force growing from nothing at the
// dead centre: d = R t^3 / 6m, so it lands at 1.65 (R/m)^(1/3) d^(2/3): 76 dB(A) at 2000 rpm and 4 bar, where the whole
// engine was measured at 77 (fig. 3.56). kKnockDb is what its bands ask for besides, the bearings' slower forces with it. A valve lands at the speed of its cam's closing ramp, 0.015 mm a degree of cam, with 90 g
// (bucket, valve, a third of its spring) on a 86 mm bore; a direct injector's needle (3 g at 1.5 m/s) strikes its stop and then
// its seat, a port one's with a third of that. (All priors.)
constexpr float kKnockOut = 0.5f, kSlapGap = 4e-5f, kSlapSec = 0.00025f, kRamp = 1.5e-5f, kValveKg = 0.09f, kNeedle = 0.0045f, kPortNeedle = 0.0015f;
constexpr float kValveSec = 0.00025f, kNeedleSec = 0.00008f;  // half a turn of a valve gear's 2 kHz; a needle's blow (prior)
constexpr float kCoverHz[4] = {4700.f, 5800.f, 7200.f, 8800.f};
}  // namespace

Block::Block(const EngineSpec& e, float fs, const Combustion* src, BlockParams p)
    : src_(src), e_(e), cyl_(e.cylinders), fs_(fs), gain_(p.gain) {
  pistonArea_ = float(M_PI) * 0.25f * e.bore * e.bore;
  const float dispL = displacement(e) * 1000.f;
  const float s = std::cbrt(std::max(dispL, 0.05f) / 2.f);  // linear size re a 2 L engine
  const float fLo = 450.f / s, fHi = 3500.f / s, fRad = 1000.f / s;
  const float mass = 15.f + 20.f * dispL;                    // block + head, kg
  const float modalMass = mass / 3.f;
  const float surface = 1.2f * s * s;                        // m², radiating area
  std::minstd_rand rng(p.seed);
  auto uni = [&] { return float(rng()) / float(rng.max()); };

  // position of each cylinder along its bank, 0..1
  std::vector<float> pos(cyl_, 0.5f);
  std::vector<int> bankOf(cyl_, 0);
  int perBank[2] = {0, 0};
  for (int c = 0; c < cyl_; ++c) { bankOf[c] = c < (int)e.bank.size() ? e.bank[c] : 0; perBank[bankOf[c]]++; }
  int seen[2] = {0, 0};
  for (int c = 0; c < cyl_; ++c) {
    const int b = bankOf[c];
    pos[c] = (seen[b]++ + 0.5f) / std::max(1, perBank[b]);
  }

  for (int k = 0; k < kModes; ++k) {
    Mode m;
    m.hz = fLo * std::pow(fHi / fLo, float(k) / (kModes - 1)) * (1.f + 0.08f * (2.f * uni() - 1.f));
    m.hz = std::min(m.hz, 0.45f * fs_);
    const float w0 = 2.f * float(M_PI) * m.hz / fs_;
    const float alpha = std::sin(w0) / (2.f * kQ);
    const float a0 = 1.f + alpha;
    m.b0 = alpha / a0;
    m.a1 = -2.f * std::cos(w0) / a0;
    m.a2 = (1.f - alpha) / a0;
    // unit-peak band-pass × peak mobility Q/(m·ω) gives velocity per newton
    m.scale = kQ / (modalMass * 2.f * float(M_PI) * m.hz);
    m.knock = std::pow(10.f, (along(kKnockDb, m.hz * s) - along(kOutDb, m.hz * s)) / 20.f);
    m.rad = surface * (uni() < 0.5f ? -1.f : 1.f) / float(kModes) * std::pow(10.f, along(kOutDb, m.hz * s) / 20.f);
    // mode shape along the bank (bending-like), symmetric or not across banks
    const float order = float(1 + k % 4), phase = float(M_PI) * uni();
    const float bankSign = uni() < 0.5f ? -1.f : 1.f;
    m.phi.resize(cyl_);
    for (int c = 0; c < cyl_; ++c)
      m.phi[c] = std::cos(float(M_PI) * order * pos[c] + phase) * (bankOf[c] ? bankSign : 1.f);
    modes_.push_back(std::move(m));
  }
  gas_ = int(modes_.size());
  for (int k = 0; k < 4; ++k) {  // the covers, which the gas does not reach
    Mode m = modes_[size_t(gas_ - 1 - k)];
    const float hz = std::min(kCoverHz[k] / s, 0.42f * fs_), w0 = 2.f * float(M_PI) * hz / fs_, alpha = std::sin(w0) / (2.f * kQ), a0 = 1.f + alpha;
    m.knock = 1.6f;
    m.hz = hz; m.b0 = alpha / a0; m.a1 = -2.f * std::cos(w0) / a0; m.a2 = (1.f - alpha) / a0;
    m.scale = kQ / (modalMass * 2.f * float(M_PI) * hz);
    m.rad = surface * (k % 2 ? -1.f : 1.f) / float(kModes);
    modes_.push_back(std::move(m));
  }
  if (!e.motor.fitted) fire_ = firingAngles(e);
  fire_.resize(size_t(cyl_), 0.f);
  push_.assign(size_t(cyl_), 0.f);
  was_.assign(size_t(cyl_), -1.f);
  shuts_.assign(size_t(cyl_), 0.f);
  valveKg_ = kValveKg * std::pow(e.bore / 0.086f, 3.f);
  dice_ = p.seed;
  // Radiation efficiency of a body small against the wavelength rises as f²
  // below ~fRad: a 2nd-order Butterworth high-pass on the radiated pressure.
  const float w = std::tan(float(M_PI) * std::min(fRad, 0.4f * fs_) / fs_), r2 = std::sqrt(2.f);
  const float nn = 1.f / (1.f + r2 * w + w * w);
  hb0_ = nn; hb1_ = -2.f * nn; hb2_ = nn;
  ha1_ = 2.f * (w * w - 1.f) * nn; ha2_ = (1.f - r2 * w + w * w) * nn;
}

float Block::transfer(int cylinder, float hz) const {
  const std::complex<float> z = std::polar(1.f, -2.f * float(M_PI) * hz / fs_);
  std::complex<float> h = 0.f;
  for (int k = 0; k < gas_; ++k) {
    const Mode& m = modes_[size_t(k)];
    h += m.phi[size_t(cylinder)] * m.rad * m.scale * m.b0 * (1.f - z * z) / (1.f + m.a1 * z + m.a2 * z * z);
  }
  return std::abs(h * pistonArea_ * gain_ * 1.2f / (4.f * float(M_PI)) * fs_ * (1.f - z) * (hb0_ + hb1_ * z + hb2_ * z * z) / (1.f + ha1_ * z + ha2_ * z * z));
}

void Block::tick(int cyl, float impulse, float sec) {
  Tick& t = tick_[next_];
  next_ = (next_ + 1) & 31;
  dice_ = dice_ * 1664525u + 1013904223u;  // (no two alike: a fifth either way)
  t.cyl = cyl;
  t.n = t.left = std::max(2, int(sec * fs_));
  t.force = 2.f * impulse / sec * (0.8f + 0.4f * float(dice_ >> 8) / 16777216.f) * kKnockOut;
  pushing_ = std::max(pushing_, t.n);
}

void Block::events(const EngineState& s) {
  const float seatKick = 1.4f * valveKg_ * kRamp * s.rpm * 3.f;  // (two valves, not quite together)
  const bool feeds = s.running && !s.fuelCut && e_.fuel.system != FuelSystem::Carburettor;
  const float needle = e_.fuel.system == FuelSystem::Direct ? kNeedle : kPortNeedle;
  const float opensAt = e_.fuel.system == FuelSystem::Direct ? 430.f : 300.f;  // into the filling cylinder, or onto its shut valve
  const float w = s.rpm / 9.5493f, r = 0.5f * e_.stroke, lambda = r / e_.conRod, m = src_->recipMass();
  for (int c = 0; c < cyl_; ++c) {
    float at = float(s.crankDeg) - fire_[size_t(c)];
    if (at < 0.f) at += 720.f;
    const float was = was_[size_t(c)];
    was_[size_t(c)] = at;
    if (was < 0.f || s.rpm < 20.f) continue;
    if (int(was / 180.f) != int(at / 180.f)) {  // a dead centre
      const bool top = (int(at / 180.f) & 1) == 0;
      const float push = (src_->cylinderPressure(c) - kAtm) * pistonArea_ - (top ? 1.f : -1.f) * m * w * w * r * (top ? 1.f + lambda : 1.f - lambda);
      const float rate = std::fabs(push) * lambda * w;
      tick(c, slap_ * m * 1.65f * std::cbrt(rate / m) * std::pow(kSlapGap, 2.f / 3.f), kSlapSec);
    }
    if (at < was) continue;
    auto passed = [&](float deg) { return was < deg && at >= deg; };
    if (passed(e_.valves.evcDeg) || passed(e_.valves.ivcDeg)) tick(c, ticks_ * seatKick, kValveSec);
    if (feeds && passed(opensAt)) {
      tick(c, ticks_ * needle, kNeedleSec);
      shuts_[size_t(c)] = (0.0012f + 0.0035f * s.load) * fs_;  // open 1.2 ms to 4.7 (a prior)
    }
  }
}

void Block::pre(const EngineState& s, Network&) {
  events(s);
  for (int c = 0; c < cyl_; ++c)
    if (shuts_[size_t(c)] > 0.f && (shuts_[size_t(c)] -= 1.f) <= 0.f) tick(c, ticks_ * (e_.fuel.system == FuelSystem::Direct ? kNeedle : kPortNeedle), kNeedleSec);
  const bool knocking = pushing_ > 0;
  if (knocking) {
    --pushing_;
    std::fill(push_.begin(), push_.end(), 0.f);
    for (Tick& t : tick_)
      if (t.left > 0) {
        const float x = (float(t.left) - 0.5f) / float(t.n);
        push_[size_t(t.cyl)] += t.force * 0.5f * (1.f - std::cos(2.f * float(M_PI) * x));
        --t.left;
      }
  }
  float q = 0.f;
  for (size_t k = 0; k < modes_.size(); ++k) {
    Mode& m = modes_[k];
    float f = 0.f;
    if (int(k) < gas_) {
      for (int c = 0; c < cyl_; ++c) f += m.phi[c] * (src_->cylinderPressure(c) - kAtm);
      f *= pistonArea_;
    }
    if (knocking)
    {
      float g = 0.f;
      for (int c = 0; c < cyl_; ++c) g += m.phi[c] * push_[size_t(c)];
      f += g * m.knock;
    }
    if (!started_) { m.x1 = m.x2 = f; }  // a new instance starts at rest under the present load
    const float y = m.b0 * (f - m.x2) - m.a1 * m.y1 - m.a2 * m.y2;
    m.x2 = m.x1; m.x1 = f; m.y2 = m.y1; m.y1 = y;
    q += m.rad * m.scale * y;
  }
  if (!started_) { q_ = q; started_ = true; }
  const float p = gain_ * 1.2f / (4.f * float(M_PI)) * (q - q_) * fs_;
  q_ = q;
  out_ = hb0_ * p + hb1_ * hx1_ + hb2_ * hx2_ - ha1_ * hy1_ - ha2_ * hy2_;
  hx2_ = hx1_; hx1_ = p; hy2_ = hy1_; hy1_ = out_;
}

}  // namespace es
