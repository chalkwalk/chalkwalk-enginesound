#pragma once
#include "es/EngineSpec.h"

namespace es {

struct EngineCoreOut {
  float torqueNm = 0;     // indicated minus friction and pumping
  float indicatedNm = 0;
  float manifoldPa = 101325, load = 1;
  bool fuelCut = false;
};

// The engine's air and torque: idle control, manifold pressure, rev limiter and
// overrun fuel cut, indicated torque and losses. Shared by Vehicle (the sound's
// own driveline) and by the race test bed's car, so both run one engine model.
class EngineCore {
 public:
  explicit EngineCore(const EngineSpec&);
  void reset(float manifoldPa = 0.35f * 101325.f);
  // pedal 0..1; aheadPa: pressure ahead of the throttle (atmospheric, or the
  // turbo's charge pressure); running: the engine is firing
  EngineCoreOut step(float dt, float rpm, float pedal, float aheadPa, bool running);
  float wotBmep(float rpm) const;
  float peakTorque() const { return peakTorque_; }
  float manifoldPa() const { return manifoldPa_; }
  // the volume between the throttle and the intake valves (the plenum): with the
  // engine's flow it sets how fast the manifold fills and empties
  void setManifoldVolume(float m3) { manifoldVolume_ = m3 > 0.f ? m3 : manifoldVolume_; }
  float idleAir() const { return idleAir_; }

 private:
  EngineSpec e_;
  float vd_, peakTorque_ = 0;
  float manifoldPa_, idleAir_ = 0, idleInt_ = 0;
  float manifoldVolume_ = 0.002f;  // m³, IntakeSpec's default plenum
  bool limiter_ = false, overrun_ = false;
};

}  // namespace es
