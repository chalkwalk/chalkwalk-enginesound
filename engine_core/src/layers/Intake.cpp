#include "es/layers/Intake.h"
#include "es/Network.h"
#include "es/layers/Combustion.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kAtm = 101325.f, kGamma = 1.4f, kRho0 = 1.2f, kC = 343.f;
double wrap720(double a) {
  a = std::fmod(a, 720.0);
  return a < 0 ? a + 720.0 : a;
}
}  // namespace

Intake::Intake(const EngineSpec& e, const IntakeSpec& in, float fs, int oversample, const Combustion* src,
               uint32_t seed)
    : e_(e), src_(src), fs_(fs), dt_(1.f / fs), rng_(seed) {
  net_ = Network::buildIntake(e, in, fs, oversample);
  fire_ = firingAngles(e);
  if ((int)fire_.size() != e.cylinders) fire_.assign(e.cylinders, 0.f);
  cyl_.assign(e.cylinders, {});
  for (auto& c : cyl_) c.V = cylinderVolume(e_, 0.f);
  const float dv = 0.36f * e.bore;  // inlet valve head, two per cylinder
  valveArea_ = 2.f * float(M_PI) * 0.25f * dv * dv;
  pistonArea_ = float(M_PI) * 0.25f * e.bore * e.bore;
  throttleArea_ = float(M_PI) * 0.25f * in.throttleDiameter * in.throttleDiameter;
  Zbody_ = kRho0 * kC / throttleArea_;
  meanA_ = 1.f - std::exp(-dt_ / 0.3f);
  rA_ = 1.f - std::exp(-dt_ / 0.02f);
  hpX_ = std::exp(-2.f * float(M_PI) * 1000.f / fs);
}

Intake::~Intake() = default;

RadiatorTap Intake::pointTap(int) const { return net_->tap(0); }

void Intake::pre(const EngineState& s, Network&) {
  const float load = std::clamp(s.load, 0.f, 1.f);
  const float Pman = manifoldPressure(load);
  const float rhoM = kRho0 * Pman / kAtm;
  const float vd = displacement(e_) / float(e_.cylinders);

  // throttle operating point: the engine's mean flow through the plate
  const float Qman = float(e_.cylinders) * 0.85f * vd * std::max(s.rpm, 1.f) / 120.f;  // at manifold density
  const float Qt = Qman * Pman / kAtm;                                                // at ambient density
  const float dp = kAtm - Pman;
  const bool choked = Pman < 0.528f * kAtm;
  const float Rmax = 50.f * Zbody_;
  const float Rtarget = choked ? Rmax : std::min(Rmax, 2.f * dp / std::max(Qt, 1e-5f));
  if (!started_) {
    // a new instance (preset change) starts at its operating point, not from rest
    started_ = true;
    R_ = Rtarget;
    for (auto& k : cyl_) k.meanU = -0.85f * vd * std::max(s.rpm, 1.f) / 120.f;
  }
  R_ += rA_ * (Rtarget - R_);
  net_->setControlResistance(R_);

  // throttle hiss: a jet through the gap, efficiency 1e-4·M⁵
  float hiss = 0.f;
  if (dp > 10.f && s.running) {
    const float u = choked ? kC : std::min(kC, std::sqrt(2.f * dp / kRho0));
    const float At = std::min(throttleArea_, Qt / (0.7f * u));
    const float M = u / kC;
    const float W = 1e-4f * M * M * M * M * M * 0.5f * kRho0 * u * u * u * At;
    const float Ysum = 2.f * throttleArea_ / (kRho0 * kC);
    const float urms = std::sqrt(W * Ysum);
    const float w = (float(rng_()) / float(rng_.max()) * 2.f - 1.f) * 1.732f;  // unit rms
    hp_ = hpX_ * (hp_ + w - lp_);  // one-pole high-pass at 1 kHz (lp_ holds the last input)
    lp_ = w;
    hiss = urms * hp_;
  }
  net_->inject(InjectPoint::Throttle, gate() * hiss);

  const float ivo = e_.valves.ivoDeg, ivc = e_.valves.ivcDeg;
  for (int c = 0; c < e_.cylinders; ++c) {
    Cyl& k = cyl_[c];
    const double local = wrap720(s.crankDeg - fire_[c]);
    const float th = float(local);
    const float V = cylinderVolume(e_, th);
    const bool inWindow = th > ivo && th < ivc;
    if (inWindow) {
      if (!k.open) {
        // inlet opens: the cylinder holds residual gas at about exhaust pressure
        k.open = true;
        k.pc = (src_ ? src_->cylinderPressure(c) : Pman) - Pman;
        k.V = V;
      }
      const float x = (th - ivo) / (ivc - ivo);
      const float sn = std::sin(float(M_PI) * x);
      const float area = valveArea_ * sn * sn;
      float Pabs = std::max(Pman + k.pc, 0.05f * kAtm);
      Pabs *= std::pow(k.V / V, kGamma);  // piston motion
      k.pc = Pabs - Pman;
      const float pb = net_->valveBlockedPressure(c);
      const float dP = std::fabs(k.pc - pb);
      const float G = 0.6f * area * std::sqrt(2.f / (rhoM * std::max(dP, 300.f)));
      const float Yh = net_->headerY(c);
      const float Geff = G * Yh / (G + Yh + 1e-12f);
      k.pc = pb + (k.pc - pb) * std::exp(-kGamma * Pabs * Geff * dt_ / V);
      net_->setValve(c, G, gate() * k.pc);
    } else {
      k.open = false;
      net_->setValve(c, 0.f, 0.f);
    }
    k.V = V;
    // the network carries the acoustic part only: return each cylinder's mean flow
    const float Uvalve = net_->valveFlow(c) + k.meanU;  // last step's flow without the correction
    k.meanU += meanA_ * (Uvalve - k.meanU);
    net_->setValveFlow(c, -k.meanU);
  }
  net_->tick();
  out_ = net_->radiated(0);
}

}  // namespace es
