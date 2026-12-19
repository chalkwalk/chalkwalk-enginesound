#include "es/layers/Block.h"
#include "es/layers/Combustion.h"
#include <cmath>
#include <random>

namespace es {
namespace {
constexpr float kAtm = 101325.f;
constexpr int kModes = 16;
constexpr float kQ = 20.f;  // loss factor ~0.05: cast structure with joints, oil, gaskets
// Calibration: a 2 L petrol engine at full load radiates ~90-95 dB at 1 m from
// the block (combustion-noise literature). Set so test::i4() at 3000 rpm WOT
// gives about that; to be checked against references (A2).
constexpr float kCal = 1.0f;
}  // namespace

Block::Block(const EngineSpec& e, float fs, const Combustion* src, BlockParams p)
    : src_(src), cyl_(e.cylinders), fs_(fs), gain_(p.gain) {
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
    m.rad = surface * (uni() < 0.5f ? -1.f : 1.f) / float(kModes);
    // mode shape along the bank (bending-like), symmetric or not across banks
    const float order = float(1 + k % 4), phase = float(M_PI) * uni();
    const float bankSign = uni() < 0.5f ? -1.f : 1.f;
    m.phi.resize(cyl_);
    for (int c = 0; c < cyl_; ++c)
      m.phi[c] = std::cos(float(M_PI) * order * pos[c] + phase) * (bankOf[c] ? bankSign : 1.f);
    modes_.push_back(std::move(m));
  }
  // Radiation efficiency of a body small against the wavelength rises as f²
  // below ~fRad: a 2nd-order Butterworth high-pass on the radiated pressure.
  const float w = std::tan(float(M_PI) * std::min(fRad, 0.4f * fs_) / fs_), r2 = std::sqrt(2.f);
  const float nn = 1.f / (1.f + r2 * w + w * w);
  hb0_ = nn; hb1_ = -2.f * nn; hb2_ = nn;
  ha1_ = 2.f * (w * w - 1.f) * nn; ha2_ = (1.f - r2 * w + w * w) * nn;
}

void Block::pre(const EngineState&, Network&) {
  float q = 0.f;
  for (auto& m : modes_) {
    float f = 0.f;
    for (int c = 0; c < cyl_; ++c) f += m.phi[c] * (src_->cylinderPressure(c) - kAtm);
    f *= pistonArea_;
    if (!started_) { m.x1 = m.x2 = f; }  // a new instance starts at rest under the present load
    const float y = m.b0 * (f - m.x2) - m.a1 * m.y1 - m.a2 * m.y2;
    m.x2 = m.x1; m.x1 = f; m.y2 = m.y1; m.y1 = y;
    q += m.rad * m.scale * y;
  }
  if (!started_) { q_ = q; started_ = true; }
  const float p = kCal * gain_ * 1.2f / (4.f * float(M_PI)) * (q - q_) * fs_;
  q_ = q;
  out_ = hb0_ * p + hb1_ * hx1_ + hb2_ * hx2_ - ha1_ * hy1_ - ha2_ * hy2_;
  hx2_ = hx1_; hx1_ = p; hy2_ = hy1_; hy1_ = out_;
}

}  // namespace es
