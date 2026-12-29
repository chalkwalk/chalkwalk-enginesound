#include "es/EngineCore.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kAtm = 101325.f;
float clampf(float x, float a, float b) { return std::min(std::max(x, a), b); }
}  // namespace

FuelDecision fuelDecision(const FuelSpec& f, bool overrun, bool limiter, bool running, bool shift) {
  FuelDecision d;
  if (!running) { d.fuelCut = true; return d; }
  if (overrun && f.system != FuelSystem::Carburettor) {
    if (f.overrunRetardDeg > 0.f) d.retardDeg = f.overrunRetardDeg;
    else if (f.overrunCut) d.fuelCut = true;
  }
  // a carburettor cannot stop its fuel, so its limiter can only cut the spark
  if (limiter || shift) {
    if (f.system == FuelSystem::Carburettor) d.sparkCut = true;
    else if (f.limiter == CutMode::Spark) {
      // a motorsport ECU's: it leaves out three cycles in five and fires the rest so late that they give next to no torque and are still
      // burning as the exhaust opens, which lights what the others left (a tuner's 60 %; the 50 degrees a prior, as the crackle map's: DESIGN §6.1.1)
      d.sparkCut = true;
      d.cutShare = 0.6f;
      d.retardDeg = 50.f;
    } else if (shift && f.overrunRetardDeg > 0.f) d.retardDeg = f.overrunRetardDeg;  // (a crackle map's bark: the fuel stays, the spark goes late)
    else d.fuelCut = true;
  }
  return d;
}

EngineCore::EngineCore(const EngineSpec& e) : e_(e), vd_(displacement(e)) {
  for (float r = 500; r <= e_.redlineRpm; r += 100)
    peakTorque_ = std::max(peakTorque_, blown(e_, r).fill * wotBmep(r) * vd_ / (4.f * float(M_PI)));
  if (e_.motor.fitted) peakTorque_ = e_.motor.peakTorque;
  reset();
}

void EngineCore::reset(float manifoldPa) {
  manifoldPa_ = manifoldPa;
  idleAir_ = idleInt_ = 0;
  limiter_ = false;
  overrun_ = false;
  motorNm_ = 0.f;
}

float EngineCore::wotBmep(float rpm) const {
  const float x = rpm / e_.redlineRpm;
  return e_.peakBmep * clampf(1.f - 1.2f * (x - e_.peakBmepAt) * (x - e_.peakBmepAt), 0.5f, 1.f);
}

Blown blown(const EngineSpec& e, float rpm) {
  const SuperchargerSpec& s = e.supercharger;
  Blown b;
  if (!s.fitted) return b;
  // It passes a fixed volume a turn, less what slips back past the rotors (600 rpm's worth, a prior, and what its inlet and clearances cost: `delivery`); the engine takes 0.85 of
  // its own; so the charge is denser by their ratio. Squeezed at 60 % efficiency (a prior), it is hotter too, and its pressure higher
  const float slip = std::clamp(s.delivery - 600.f / std::max(s.ratio * rpm, 1.f), 0.f, 1.f);
  b.fill = std::clamp(2.f * s.displacement * s.ratio * slip / (0.85f * displacement(e)), 1.f, 1.8f);
  if (b.fill <= 1.f) return b;
  float pr = b.fill;
  for (int i = 0; i < 8; ++i) pr = b.fill * (1.f + (std::pow(pr, 0.2857f) - 1.f) / 0.6f);
  b.pressurePa = (pr - 1.f) * kAtm;
  return b;
}

float EngineCore::pedalFor(float torqueNm, float rpm, float aheadPa) const {
  aheadPa *= blown(e_, rpm).fill;
  const float torqueScale = vd_ / (4.f * float(M_PI)), lost = (0.02f + 1.5e-5f * rpm) * 1e6f + kAtm - manifoldPa_;
  const float eff = (torqueNm / torqueScale + lost) / wotBmep(rpm);
  const float floor = clampf(0.28f - 0.08f * rpm / e_.redlineRpm, 0.20f, 0.28f) * kAtm;
  const float f = clampf(((0.18f + 0.82f * eff) * kAtm - floor) / std::max(aheadPa - floor, 1.f), 0.f, 1.f);
  return 1.f - std::sqrt(1.f - f);
}

// A permanent-magnet motor and its inverter: constant torque up to the base speed, constant power
// above it (field weakening), regeneration as the pedal is let up, iron and bearing drag.
EngineCoreOut EngineCore::stepMotor(float dt, float rpm, float pedal, bool running) {
  const MotorSpec& m = e_.motor;
  const float w = std::fabs(rpm) * 2.f * float(M_PI) / 60.f, dir = rpm < 0.f ? -1.f : 1.f;
  const float most = std::min(m.peakTorque * torqueLimit_, m.powerAt(std::fabs(rpm)) * driveLimit_ / std::max(w, 1.f));
  const float top = clampf((e_.redlineRpm - std::fabs(rpm)) / m.limiterBandRpm, 0.f, 1.f);  // the inverter's speed limit
  const float rest = coastPedal(rpm);
  float want = 0.f;
  if (running) {
    if (pedal > rest) want = most * (pedal - rest) / (1.f - rest) * top;
    else {
      // (it ends at some 16 km/h, from where the car rolls on to its creep, but for one-pedal driving, which stops the car)
      const float slow = onePedal_ ? clampf(std::fabs(rpm) / 150.f, 0.f, 1.f) : clampf((std::fabs(rpm) - 1300.f) / 600.f, 0.f, 1.f);
      const float can = std::min(m.peakTorque * torqueLimit_, regenW_ / std::max(w, 1.f));
      want = -dir * std::min({m.liftRegenNm * std::min(liftFull_ * (1.f - pedal / rest), liftShare_), can}) * slow;  // (one slope for every level, each to its own most)
    }
  }
  motorNm_ += (want - motorNm_) * std::min(dt / 0.02f, 1.f);  // current and pedal filtering: a prior
  EngineCoreOut o;
  o.manifoldPa = kAtm;
  o.load = std::fabs(motorNm_) / m.peakTorque;
  o.indicatedNm = std::max(motorNm_, 0.f);
  o.torqueNm = motorNm_ - dir * std::min(w / 5.f, 1.f) * (1.5f + 0.0004f * std::fabs(rpm));
  return o;
}

EngineCoreOut EngineCore::step(float dt, float rpm, float pedal, float aheadPa, bool running, bool shift) {
  if (e_.motor.fitted) return stepMotor(dt, rpm, pedal, running);
  const float torqueScale = vd_ / (4.f * float(M_PI));  // N·m per Pa of mean pressure
  // (a blower's charge is told by its density, as pressure at the air's own temperature)
  const Blown sc = blown(e_, rpm);
  aheadPa *= sc.fill;
  const bool lag = armed_ && running && pedal < 0.02f && rpm > kAntiLagRpm;
  if (lag) pedal = kAntiLagPedal;
  // Idle controller: PI on bypass air, only while running.
  if (running) {
    const float err = (e_.idleRpm - rpm) / e_.idleRpm;
    idleInt_ = clampf(idleInt_ + err * 0.4f * dt, -0.05f, 0.15f);
    idleAir_ = clampf(0.6f * err + idleInt_, 0.f, 0.2f);
  } else {
    idleAir_ = 0;
  }
  const float thr = clampf(pedal + idleAir_ * (1.f - pedal), 0.f, 1.f);

  // Manifold pressure: progressive throttle map between the closed-throttle floor
  // (lower at high rpm) and the pressure ahead of the throttle. It gets there at the
  // rate the cylinders draw on the plenum: the mean-value model's
  // dp/dt = (RT/V)(m_throttle - m_cylinders) (Hendricks and Sorenson, SAE 900616),
  // linearised with the throttle choked, has tau = 120 V / (eta_v Vd rpm), eta_v ~0.85.
  const float floor = clampf(0.28f - 0.08f * rpm / e_.redlineRpm, 0.20f, 0.28f) * kAtm;
  const float f = 1.f - (1.f - thr) * (1.f - thr);
  const float target = floor + (aheadPa - floor) * f;
  const float tau = 120.f * manifoldVolume_ / (0.85f * vd_ * std::max(rpm, 300.f));
  manifoldPa_ += (target - manifoldPa_) * std::min(dt / tau, 1.f);

  EngineCoreOut o;
  o.manifoldPa = manifoldPa_;
  o.load = manifoldPa_ / kAtm;

  // Fuel cut: overrun, and the rev limiter with 150 rpm hysteresis.
  if (rpm >= e_.redlineRpm) limiter_ = true;
  if (rpm < e_.redlineRpm - 150.f) limiter_ = false;
  // Overrun cut-off with a reinstatement speed below it, as ECUs do (cut-off
  // ~1.4x idle, fuel back at ~1.15x): without the gap, an engine held near the
  // threshold by the wheels cuts and refires cycle by cycle (audible misses).
  if (pedal >= 0.02f || rpm < 1.15f * e_.idleRpm) overrun_ = false;
  else if (rpm > 1.4f * e_.idleRpm && idleAir_ <= 0.f) overrun_ = true;
  const FuelDecision fd = fuelDecision(e_.fuel, overrun_, limiter_ || told_ || lag, running, shift);
  o.antiLag = lag;
  o.limiter = limiter_ || told_;
  o.fuelCut = fd.fuelCut; o.sparkCut = fd.sparkCut; o.retardDeg = fd.retardDeg; o.cutShare = fd.cutShare;

  // indicated work above the charge needed to overcome residuals and heat loss
  const float eff = clampf((o.load - 0.18f) / 0.82f, 0.f, 2.f);
  o.indicatedNm = (o.fuelCut || o.sparkCut) ? 0.f : wotBmep(rpm) * eff * torqueScale;
  const float fmep = (0.02f + 1.5e-5f * rpm) * 1e6f;
  const float pmep = kAtm - manifoldPa_;
  o.torqueNm = o.indicatedNm - (rpm > 0.f ? (fmep + pmep) * torqueScale : 0.f);
  if (e_.supercharger.fitted && rpm > 0.f) {
    // the belt's share: a Roots blower does its work against the whole pressure at once, dp V a turn, at 0.9 (a prior); with the bypass
    // open there is next to none
    o.blowerPa = sc.fill > 1.f ? sc.pressurePa * clampf((manifoldPa_ - kAtm) / ((sc.fill - 1.f) * kAtm), 0.f, 1.f) : 0.f;
    o.torqueNm -= (o.blowerPa + 3000.f) * e_.supercharger.displacement * e_.supercharger.ratio / (2.f * float(M_PI) * 0.9f);
  }
  return o;
}

}  // namespace es
