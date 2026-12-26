#include "es/TurboModel.h"
#include "es/ExhaustHeat.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kAtm = 101325.f, kR = 287.f;
constexpr float kT1 = 300.f, kCp = 1005.f;                   // compressor inlet air
constexpr float kCpE = 1150.f, kGammaE = 1.33f;              // exhaust gas
constexpr float kPsi = 0.9f, kEtaT = 0.68f, kFric = 6e-7f;   // work coefficient, turbine η, W/(rad/s)²
constexpr int kEvery = 16;

// Isentropic nozzle mass flux factor for pressure ratio pr = p_out/p_in.
float flowFactor(float pr, float g) {
  const float crit = std::pow(2.f / (g + 1.f), g / (g - 1.f));
  pr = std::max(pr, crit);
  return std::sqrt(2.f * g / (g - 1.f) * (std::pow(pr, 2.f / g) - std::pow(pr, (g + 1.f) / g)));
}
}  // namespace

void VentJet::set(const Vent& v, float fs) {
  constexpr float kRho0 = 1.2f, kC = 343.f;
  const float boost = v.chargePa - kAtm;
  if (v.kgS <= 0.f || boost <= 0.f) { scale_ = 0.f; return; }
  const float rho2 = v.chargePa / (kR * 320.f);
  const float uj = v.chargePa > 1.89f * kAtm ? kC : std::min(kC, std::sqrt(2.f * boost / rho2));
  const float Mj = uj / kC;
  const float Aj = v.kgS / (rho2 * uj);
  const float Wj = 1e-4f * Mj * Mj * Mj * Mj * Mj * 0.5f * rho2 * uj * uj * uj * Aj;
  const float prms = std::sqrt(Wj * kRho0 * kC / (4.f * float(M_PI)));
  const float fp = std::clamp(0.2f * uj / 0.022f, 500.f, 0.4f * fs);
  const float q = 0.7f, w0 = 2.f * float(M_PI) * fp / fs, al = std::sin(w0) / (2.f * q);
  const float a0 = 1.f + al;
  b0_ = al / a0; a1_ = -2.f * std::cos(w0) / a0; a2_ = (1.f - al) / a0;
  scale_ = prms * std::sqrt(0.5f * fs / (fp / q));
}

TurboModel::TurboModel(const TurboSpec& t, const EngineSpec& e, float fs)
    : spec_(t), redline_(e.redlineRpm), fs_(fs) {
  const float D = std::max(t.compressorDiameter, 0.02f);
  inertia_ = 64.f * std::pow(D, 5.f);  // both wheels and shaft: 2.4e-5 kg·m² at 52 mm
  const float Dt = 0.9f * D;
  nozzleArea_ = 0.4f * std::max(t.turbineAR, 0.2f) * float(M_PI) * 0.25f * Dt * Dt;
  bovArea_ = float(M_PI) * 0.25f * 0.022f * 0.022f;
  inducerArea_ = 0.7f * float(M_PI) * 0.25f * D * D;
  chargeVolume_ = 0.003f + 1.5f * displacement(e);  // charge pipes, intercooler, throttle body
  reset();
}

void TurboModel::reset() {
  s_ = TurboState{};
  if (spec_.fitted) s_.omega = 1500.f;
  bovOpen_ = false;
  wgInt_ = 0;
  count_ = 0;
  accKgS_ = accLoad_ = accRpm_ = accAbsKgS_ = accW_ = 0;
  dpHold_ = 0;
  etaC_ = 0.7f;
  absSmooth_ = 0;
}

// Compressor pressure rise against flow at the current speed (Greitzer/Moore form):
// past the surge line (flow coefficient 0.04) it holds dpHold (falling past choke,
// 0.16); below it the slope is positive (the unstable branch) down to 0.5·dpHold at
// zero flow; in reverse the wheel is an orifice. Less the dynamic head at the inducer.
float TurboModel::compressorRise(float mc, float U) const {
  const float rho1 = kAtm / (kR * kT1), D = spec_.compressorDiameter;
  const float phi = (mc / rho1) / (std::max(U, 20.f) * D * D);
  constexpr float kSurge = 0.04f, kChoke = 0.16f;
  float shape;
  if (phi >= kSurge) shape = phi > kChoke ? std::max(1.f - 6.f * (phi / kChoke - 1.f), -0.5f) : 1.f;
  else if (phi >= 0.f) { const float r = phi / kSurge; shape = 0.5f + 0.5f * r * (2.f - r); }
  else shape = 0.5f;
  const float A = mc >= 0.f ? inducerArea_ : 0.6f * inducerArea_;
  const float head = mc * std::fabs(mc) / (2.f * rho1 * A * A);
  return dpHold_ * shape - head;
}

void TurboModel::step(float engineKgS, float load, float rpm, bool throttleClosed, bool fuelCut, float gasK) {
  if (!spec_.fitted) return;
  const float dt = 1.f / fs_;
  const float U = s_.omega * 0.5f * spec_.compressorDiameter;
  const float boost = s_.chargePa - kAtm;

  // blow-off valve, referenced to manifold vacuum: opens on a lift against boost,
  // then stays open while the throttle is shut
  if (spec_.blowOffValve) {
    if (throttleClosed && boost > 15000.f) bovOpen_ = true;
    if (!throttleClosed) bovOpen_ = false;
  }
  const float rho2 = s_.chargePa / (kR * 320.f);
  s_.bovKgS = bovOpen_ && boost > 0.f ? 0.7f * bovArea_ * std::sqrt(2.f * rho2 * boost) : 0.f;

  // compressor duct (inertance L/A) and charge volume: surge when the flow falls
  // onto the rising branch of the characteristic
  constexpr float kDuctLen = 1.0f;  // the inlet air column from the airbox through the wheel
  const float mc = s_.compressorKgS;
  s_.compressorKgS += dt * (inducerArea_ / kDuctLen) * (compressorRise(mc, U) - boost);
  const float c2 = 1.4f * kR * 320.f;
  s_.chargePa += dt * (c2 / chargeVolume_) * (mc - engineKgS - s_.bovKgS);
  s_.chargePa = std::max(s_.chargePa, 0.5f * kAtm);
  // work on the air: forward compression, or churning the reverse flow
  const float pr = std::max(s_.chargePa / kAtm, 1.f);
  accW_ += std::fabs(mc) * kCp * kT1 * (std::pow(pr, 0.2857f) - 1.f) / etaC_;
  accAbsKgS_ += std::fabs(mc);

  accKgS_ += engineKgS; accLoad_ += load; accRpm_ += rpm;
  if (++count_ < kEvery) return;
  const float inv = 1.f / float(count_);
  update(float(count_) / fs_, accKgS_ * inv, accLoad_ * inv, accRpm_ * inv, accAbsKgS_ * inv, accW_ * inv, fuelCut, gasK);
  count_ = 0;
  accKgS_ = accLoad_ = accRpm_ = accAbsKgS_ = accW_ = 0;
}

void TurboModel::update(float dt, float engineKgS, float load, float rpm, float absKgS, float compW, bool fuelCut, float gasK) {
  const float D = spec_.compressorDiameter;
  const float U = s_.omega * 0.5f * D;
  const float boost = s_.chargePa - kAtm;

  // the pressure rise the compressor can hold at this tip speed: Euler work ψ·U² at
  // a fixed-shape efficiency in the flow coefficient
  // (efficiency from the flow smoothed over 20 ms: read per update it closes a
  // sampled loop flow -> efficiency -> pressure rise -> flow that rings at fs/64)
  const float rho1 = kAtm / (kR * kT1);
  absSmooth_ += (absKgS - absSmooth_) * std::min(1.f, dt / 0.02f);
  const float phi = (absSmooth_ / rho1) / (std::max(U, 20.f) * D * D);
  const float x = (phi - 0.06f) / 0.06f;
  etaC_ = std::clamp(0.76f * (1.f - 0.5f * x * x), 0.45f, 0.76f);
  dpHold_ = kAtm * (std::pow(1.f + etaC_ * kPsi * U * U / (kCp * kT1), 3.5f) - 1.f);
  s_.compressorW = compW;

  // wastegate actuator on boost
  const float set = std::max(spec_.wastegateBoostPa, 5000.f);
  // spring (proportional) plus the ECU's closed-loop trim (integral, 0.3 s)
  if (boost > 0.6f * set)  // no windup while spooling
    wgInt_ = std::clamp(wgInt_ + dt * (boost - set) / (1.5f * set) / 0.3f, -0.5f, 1.f);
  const float wgT = std::clamp((boost - 0.65f * set) / (1.5f * set) + wgInt_, 0.f, 1.f);
  s_.wastegate += (wgT - s_.wastegate) * std::min(1.f, dt / 0.02f);  // diaphragm actuator
  // turbine: nozzle + wastegate port pass the exhaust flow; solve the inlet pressure
  s_.turbineInK = gasK > 0.f ? gasK : fuelCut ? kFuelCutExhaustK : exhaustGasK(rpm, load);
  const float mt = engineKgS * (fuelCut ? 1.f : 1.07f);
  const float A = nozzleArea_ * (1.f + 2.f * s_.wastegate);
  const float k = 0.9f * A / std::sqrt(kR * s_.turbineInK);
  float lo = kAtm, hi = 8.f * kAtm;
  for (int i = 0; i < 22; ++i) {
    const float mid = 0.5f * (lo + hi);
    (k * mid * flowFactor(kAtm / mid, kGammaE) < mt ? lo : hi) = mid;
  }
  const float pIn = 0.5f * (lo + hi);
  s_.turbineInPa = pIn - kAtm;
  s_.exhaustKgS = mt / (1.f + 2.f * s_.wastegate);
  const float Pt = kEtaT * s_.exhaustKgS * kCpE * s_.turbineInK *
                   (1.f - std::pow(kAtm / pIn, (kGammaE - 1.f) / kGammaE));
  const float Pf = kFric * s_.omega * s_.omega;
  s_.omega += (Pt - s_.compressorW - Pf) / (inertia_ * std::max(s_.omega, 300.f)) * dt;
  s_.omega = std::clamp(s_.omega, 0.f, 30000.f);
}

}  // namespace es
