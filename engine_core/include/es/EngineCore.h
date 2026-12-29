#pragma once
#include <algorithm>
#include <cmath>
#include "es/EngineSpec.h"

namespace es {

struct EngineCoreOut {
  float torqueNm = 0;     // indicated minus friction and pumping
  float indicatedNm = 0;
  float manifoldPa = 101325, load = 1;
  bool fuelCut = false;   // no fuel metered this cycle
  bool sparkCut = false;  // fuel metered but not fired (ignition-cut limiter)
  float cutShare = 1;     // of the cycles, while sparkCut
  float blowerPa = 0.f;   // what its supercharger holds across itself
  bool limiter = false;   // at the rev limiter
  bool antiLag = false;   // the foot off, and the mixture burning in the exhaust instead, to keep the turbo turning
  float retardDeg = 0;    // spark retard from MBT (a "pops" map on overrun)
};

// What the engine's fuel system and control do in a given state: overrun (closed
// pedal above the cut-off speed), at the limiter, or stopped (DESIGN §6.1.1).
// cutShare: of the cycles, those a spark cut leaves unfired.
struct FuelDecision { bool fuelCut = false, sparkCut = false; float retardDeg = 0, cutShare = 1; };
FuelDecision fuelDecision(const FuelSpec&, bool overrun, bool limiter, bool running, bool shift = false);

// The engine's air and torque: idle control, manifold pressure, rev limiter and
// overrun fuel cut, indicated torque and losses. Shared by Vehicle (the sound's
// own driveline) and by the race test bed's car, so both run one engine model.
class EngineCore {
 public:
  explicit EngineCore(const EngineSpec&);
  void reset(float manifoldPa = 0.35f * 101325.f);
  // pedal 0..1; aheadPa: pressure ahead of the throttle (atmospheric, or the
  // turbo's charge pressure); running: the engine is firing
  EngineCoreOut step(float dt, float rpm, float pedal, float aheadPa, bool running, bool shift = false);
  // an outside engine this one follows is at its limiter (its speed, seen only now and then, may never show it)
  void tellLimiter(bool on) { told_ = on; }
  // A rally turbo's anti-lag (DESIGN §6.1.1): with the foot off above kAntiLagRpm the throttle is held this far open, the fuel stays on, and
  // the spark is cut and retarded as at the limiter
  static constexpr float kAntiLagRpm = 2500.f, kAntiLagPedal = 0.2f;
  void setAntiLag(bool armed) { armed_ = armed; }
  // the pedal that gives this torque once the manifold has filled, from where it stands (a blip's)
  float pedalFor(float torqueNm, float rpm, float aheadPa) const;
  float wotBmep(float rpm) const;
  float peakTorque() const { return peakTorque_; }
  float manifoldPa() const { return manifoldPa_; }
  // the volume between the throttle and the intake valves (the plenum): with the
  // engine's flow it sets how fast the manifold fills and empties
  void setManifoldVolume(float m3) { manifoldVolume_ = m3 > 0.f ? m3 : manifoldVolume_; }
  // a motor's limits this moment: its battery's, as a share of full power and as the power it takes back (W, at the
  // shafts), and the share of the motors' torque there is to use (one of two out of action)
  void setMotorLimits(float drive, float regenW, float torque = 1.f) { driveLimit_ = drive; regenW_ = regenW; torqueLimit_ = torque; }
  // the most the motors brake with as the pedal is let up, as a share of the spec's liftRegenNm, and whether it is one-pedal driving:
  // braking down to a stop, where otherwise it ends at some 16 km/h
  // full: the strongest level's share, which the pedal let up altogether asks for
  void setLiftRegen(float share, bool onePedal, float full = 1.f) { liftShare_ = share; onePedal_ = onePedal; liftFull_ = std::max(full, share); }
  // An electric car's pedal asks for a speed: held here the motors do nothing at this one. Further down they drive by the difference, less far they
  // brake by it, up to the level's most. Half the travel is half the top speed, and so on (the owner's; the 3% of free play at a stand is a prior)
  float coastPedal(float rpm) const { return std::clamp(rpm / std::max(e_.redlineRpm, 1.f), 0.03f, 0.97f); }
  float idleAir() const { return idleAir_; }

 private:
  EngineCoreOut stepMotor(float dt, float rpm, float pedal, bool running);
  float liftShare_ = 1.f, liftFull_ = 1.f;
  bool onePedal_ = false;
  float driveLimit_ = 1.f, regenW_ = 1e9f, torqueLimit_ = 1.f, motorNm_ = 0.f;
  EngineSpec e_;
  float vd_, peakTorque_ = 0;
  float manifoldPa_, idleAir_ = 0, idleInt_ = 0;
  float manifoldVolume_ = 0.002f;  // m³, IntakeSpec's default plenum
  bool limiter_ = false, overrun_ = false, told_ = false, armed_ = false;
};

}  // namespace es
