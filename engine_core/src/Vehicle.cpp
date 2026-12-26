#include "es/Vehicle.h"
#include "es/ExhaustHeat.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kAtm = 101325.f;
constexpr float kRadToRpm = 60.f / (2.f * float(M_PI));
constexpr float kStallRpm = 250.f, kCatchRpm = 450.f;
float clampf(float x, float a, float b) { return std::min(std::max(x, a), b); }
float slew(float x, float target, float maxStep) {
  return x + clampf(target - x, -maxStep, maxStep);
}
}  // namespace

Vehicle::Vehicle(const EngineSpec& e, const CarSpec& c, float fs, const TurboSpec& t)
    : e_(e), car_(c), dt_(1.f / fs), vd_(displacement(e)), core_(e), turbo_(t, e, fs) {
  peakTorque_ = core_.peakTorque();
  // the clutch is sized for the boosted torque
  clutchTorque_ = peakTorque_ * (t.fitted ? 1.f + std::max(t.wastegateBoostPa, 0.f) / kAtm : 1.f);
  reset(e_.idleRpm, 0, true);
}

void Vehicle::reset(float rpm, float speedMs, bool running, int gear) {
  s_ = EngineState{};
  s_.rpm = rpm; s_.omega = rpm / kRadToRpm; s_.speedMs = speedMs;
  s_.running = running; s_.gear = gear;
  s_.manifoldPa = 0.35f * kAtm;
  core_.reset(s_.manifoldPa);
  locked_ = gear > 0;
  turbo_.reset();
}

// Turbo shaft, fed by the engine's air flow; publishes its state.
void Vehicle::stepTurbo() {
  if (!turbo_.fitted()) return;
  // air the engine draws (a closed throttle still passes about 0.25 atm worth)
  const float pm = std::max(s_.manifoldPa, 0.25f * kAtm);
  const float kgs = s_.running ? 0.85f * pm / (287.f * 320.f) * vd_ * s_.rpm / 120.f : 0.f;
  const bool closed = (ctl_.forced ? ctl_.forcedLoad : ctl_.throttle) < 0.1f;
  // (a cut that leaves some cycles fired burns the rest in the manifold: the turbine stays hot)
  turbo_.step(kgs, s_.load, s_.rpm, closed && !s_.antiLag, s_.fuelCut || (s_.sparkCut && s_.cutShare >= 1.f), s_.antiLag ? kAntiLagK : 0.f);
  s_.turbo = turbo_.state();
  s_.turboRpm = s_.turbo.omega * kRadToRpm;
  s_.boostPa = s_.turbo.chargePa - kAtm;
  s_.turbineInPa = s_.turbo.turbineInPa;
}

// Full-throttle brake mean effective pressure against rpm: a broad bell.
const EngineState& Vehicle::step() {
  const float dt = dt_;
  const float torqueScale = vd_ / (4.f * float(M_PI));  // N·m per Pa of mean pressure

  s_.reverse = ctl_.external && ctl_.gear < 0;
  s_.starter = ctl_.starter;
  if (ctl_.forced) {
    float rpm = slew(s_.rpm, ctl_.forcedRpm, 20000.f * dt);
    s_.load = slew(s_.load, ctl_.forcedLoad, 5.f * dt);
    s_.manifoldPa = s_.load * kAtm;
    s_.rpm = rpm; s_.omega = rpm / kRadToRpm;
    s_.running = true;
    {
      // a forced closed throttle is overrun
      const bool overrun = ctl_.forcedLoad < 0.02f;
      const FuelDecision fd = fuelDecision(e_.fuel, overrun, rpm >= e_.redlineRpm, true, ctl_.forcedCut);
      s_.fuelCut = fd.fuelCut; s_.sparkCut = fd.sparkCut; s_.retardDeg = fd.retardDeg; s_.cutShare = fd.cutShare;
    }
    s_.throttle = ctl_.forcedLoad;
    if (e_.supercharger.fitted) s_.boostPa = s_.blowerPa = blown(e_, rpm).pressurePa * clampf((s_.load - 1.f) / std::max(blown(e_, rpm).fill - 1.f, 0.01f), 0.f, 1.f);
    if (e_.motor.fitted)
      s_.torqueNm = ctl_.forcedLoad * std::min(e_.motor.peakTorque, e_.motor.powerAt(s_.rpm) / std::max(s_.omega, 1.f));
    else s_.torqueNm = ((s_.fuelCut || s_.sparkCut) ? 0.f : wotBmep(rpm) * clampf((s_.load - 0.18f) / 0.82f, 0.f, 2.f)) * torqueScale;
    stepTurbo();
  } else if (ctl_.external) {
    // Follow the outside driveline: its physics integrates the crank.
    s_.running = ctl_.externalRunning;
    s_.throttle = slew(s_.throttle, ctl_.throttle, dt / 0.06f);  // (likewise: a plate that jumped 60 times a second was heard)
    stepTurbo();
    const float ahead = turbo_.fitted() ? turbo_.state().chargePa : kAtm;
    s_.rpm = slew(s_.rpm, std::max(ctl_.externalRpm, 0.f), 200000.f * dt);  // smooths frame steps
    s_.omega = s_.rpm / kRadToRpm;
    core_.tellLimiter(ctl_.externalLimiter);
    core_.setAntiLag(ctl_.externalAntiLag);
    const EngineCoreOut o = core_.step(dt, s_.rpm, s_.throttle, ahead, ctl_.externalRunning, ctl_.externalShiftCut);
    s_.manifoldPa = o.manifoldPa; s_.load = o.load; s_.fuelCut = o.fuelCut; s_.torqueNm = o.torqueNm;
    s_.sparkCut = o.sparkCut; s_.retardDeg = o.retardDeg; s_.cutShare = o.cutShare;
    s_.blowerPa = o.blowerPa;
    if (e_.supercharger.fitted) s_.boostPa = o.blowerPa;
    s_.antiLag = o.antiLag;
    if (e_.motor.fitted) s_.torqueNm = ctl_.externalTorqueNm;
    s_.gear = std::min<int>(std::max(ctl_.gear, 0), (int)car_.gearRatios.size());
    s_.speedMs = ctl_.externalSpeedMs;
    for (int i = 0; i < 4; ++i) s_.tyres[i] = ctl_.tyres[i];
    for (int i = 0; i < 2; ++i) { s_.motorOn[i] = ctl_.motorOn[i]; s_.motorTurns[i] = ctl_.motorTurns[i]; }
    s_.airSpeedMs = ctl_.airSpeedMs;
    s_.blow = ctl_.blow;
    s_.whole = ctl_.externalPower;
    s_.leftOut = clampf(ctl_.externalLeftOut, 0.f, 1.f);
    s_.rain = ctl_.rain;
    s_.dragArea = ctl_.dragArea;
    s_.inputShaftOmega = s_.omega;
  } else {
    s_.throttle = ctl_.throttle;
    stepTurbo();
    const float ahead = turbo_.fitted() ? turbo_.state().chargePa : kAtm;
    const EngineCoreOut o = core_.step(dt, s_.rpm, ctl_.throttle, ahead, s_.running);
    s_.manifoldPa = o.manifoldPa; s_.load = o.load; s_.fuelCut = o.fuelCut;
    s_.sparkCut = o.sparkCut; s_.retardDeg = o.retardDeg; s_.cutShare = o.cutShare;
    s_.blowerPa = o.blowerPa;
    if (e_.supercharger.fitted) s_.boostPa = o.blowerPa;
    const float tInd = o.indicatedNm;
    float tLoss = tInd - o.torqueNm;
    if (s_.omega <= 0.f) tLoss = 0.f;
    float tStarter = (ctl_.starter && !s_.running) ? 0.6f * peakTorque_ : 0.f;
    const float tEngine = tInd - tLoss + tStarter;
    s_.torqueNm = tInd - tLoss;

    // Driveline.
    const int gear = std::min<int>(std::max(ctl_.gear, 0), (int)car_.gearRatios.size());
    s_.gear = gear;
    const float r = car_.wheelRadius;
    const float v = s_.speedMs;
    const float fRes = (v > 0.01f) ? 0.5f * 1.2f * car_.cdA * v * v + car_.rollCoeff * car_.mass * 9.81f : 0.f;
    const float fBrakeMax = ctl_.brake * car_.brakeTorqueMax / r;
    float accelV = 0.f;  // vehicle acceleration from engine (filled below)
    float alphaE;
    const float je = e_.inertia;

    if (gear == 0) {
      locked_ = false;
      alphaE = tEngine / je;
      s_.inputShaftOmega = ctl_.clutch > 0.5f ? s_.omega : s_.inputShaftOmega * 0.999f;
    } else {
      const float g = car_.gearRatios[gear - 1] * car_.finalDrive;
      const float wc = (v / r) * g;  // clutch output speed
      const float capacity = ctl_.clutch * 1.5f * clutchTorque_;
      const float jv = car_.mass * r * r / (g * g);
      const float tRes = (fRes + (v > 0.01f ? fBrakeMax : 0.f)) * r / g;
      if (locked_) {
        alphaE = (tEngine - tRes) / (je + jv);
        const float tc = tEngine - je * alphaE;
        if (std::fabs(tc) > capacity) locked_ = false;
      }
      if (!locked_) {
        const float slip = s_.omega - wc;
        const float tc = capacity * (slip > 0 ? 1.f : -1.f) * std::min(1.f, std::fabs(slip) / 0.5f);
        alphaE = (tEngine - tc) / je;
        accelV = (tc * g / r) / car_.mass;
        if (std::fabs(slip) < 0.5f && capacity > 0.f) {
          // lock if the clutch could hold the shared acceleration
          const float aLock = (tEngine - tRes) / (je + jv);
          if (std::fabs(tEngine - je * aLock) <= capacity) locked_ = true;
        }
      }
      s_.inputShaftOmega = locked_ ? s_.omega : wc;
    }

    if (gear > 0 && locked_) {
      const float g = car_.gearRatios[gear - 1] * car_.finalDrive;
      s_.omega += alphaE * dt;
      s_.omega = std::max(s_.omega, 0.f);
      s_.speedMs = s_.omega * r / g;
    } else {
      s_.omega = std::max(s_.omega + alphaE * dt, 0.f);
      float a = accelV - fRes / car_.mass;
      float vn = s_.speedMs + a * dt;
      const float dvBrake = fBrakeMax / car_.mass * dt;
      vn = vn > 0 ? std::max(vn - dvBrake, 0.f) : 0.f;
      s_.speedMs = vn;
    }
    s_.rpm = s_.omega * kRadToRpm;

    // Stall and catch.
    if (e_.motor.fitted) s_.running = true;  // (nothing to stall)
    else if (s_.running && s_.rpm < kStallRpm && !ctl_.starter) {
      s_.running = false;
    }
    if (!s_.running && s_.rpm >= kCatchRpm && ctl_.starter) s_.running = true;
    if (!s_.running && s_.rpm < 30.f && !ctl_.starter) { s_.omega = 0; s_.rpm = 0; }
  }

  const float gearOut = (s_.gear > 0) ? car_.finalDrive : car_.finalDrive;
  s_.outputShaftOmega = (s_.speedMs / car_.wheelRadius) * gearOut;
  // Crank speed ripple: the torque's departure from its cycle mean (a
  // low-pass over two cycles) accelerates the crank's own inertia alone, the
  // driveline's compliance isolating the car's above a few Hz; a leak of the
  // same span keeps the ripple's mean at zero (the mean is the driveline's).
  if (s_.omega > 1.f) {
    const float tau = 2.f * 4.f * float(M_PI) / std::max(s_.omega, 30.f);  // two cycles (720° each)
    torqueMean_ += (crankTorque_ - torqueMean_) * std::min(dt / tau, 1.f);
    ripple_ += ((crankTorque_ - torqueMean_) / e_.inertia - ripple_ / tau) * dt;
    ripple_ = std::clamp(ripple_, -0.5f * s_.omega, 0.5f * s_.omega);
  } else {
    torqueMean_ = ripple_ = 0;
  }
  s_.crankOmega = s_.omega + ripple_;
  s_.crankDeg += double(s_.crankOmega) * dt * 180.0 / M_PI;
  if (s_.crankDeg >= 720.0) s_.crankDeg -= 720.0;
  return s_;
}

}  // namespace es
