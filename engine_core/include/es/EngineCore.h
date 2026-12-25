#pragma once
#include "es/EngineSpec.h"

namespace es {

struct EngineCoreOut {
  float torqueNm = 0;     // indicated minus friction and pumping
  float indicatedNm = 0;
  float manifoldPa = 101325, load = 1;
  bool fuelCut = false;   // no fuel metered this cycle
  bool sparkCut = false;  // fuel metered but not fired (ignition-cut limiter)
  float retardDeg = 0;    // spark retard from MBT (a "pops" map on overrun)
};

// What the engine's fuel system and control do in a given state: overrun (closed
// pedal above the cut-off speed), at the limiter, or stopped (DESIGN §6.1.1).
struct FuelDecision { bool fuelCut = false, sparkCut = false; float retardDeg = 0; };
FuelDecision fuelDecision(const FuelSpec&, bool overrun, bool limiter, bool running);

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
  // a motor's limits this moment: its battery's, as a share of full power and as the power it takes back (W, at the
  // shafts), and the share of the motors' torque there is to use (one of two out of action)
  void setMotorLimits(float drive, float regenW, float torque = 1.f) { driveLimit_ = drive; regenW_ = regenW; torqueLimit_ = torque; }
  // what lifting off does: the regeneration as a share of the spec's liftRegenNm, and whether it is one-pedal driving:
  // braking down to a stop, over a longer first part of the pedal's travel
  void setLiftRegen(float share, bool onePedal) { liftShare_ = share; onePedal_ = onePedal; }
  float liftTravel() const { return onePedal_ ? 0.2f : 0.06f; }  // pedal travel over which regeneration gives way to drive (priors)
  float idleAir() const { return idleAir_; }

 private:
  EngineCoreOut stepMotor(float dt, float rpm, float pedal, bool running);
  float liftShare_ = 1.f;
  bool onePedal_ = false;
  float driveLimit_ = 1.f, regenW_ = 1e9f, torqueLimit_ = 1.f, motorNm_ = 0.f;
  EngineSpec e_;
  float vd_, peakTorque_ = 0;
  float manifoldPa_, idleAir_ = 0, idleInt_ = 0;
  float manifoldVolume_ = 0.002f;  // m³, IntakeSpec's default plenum
  bool limiter_ = false, overrun_ = false;
};

}  // namespace es
