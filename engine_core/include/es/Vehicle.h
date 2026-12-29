#pragma once
#include "es/Echoes.h"
#include <cstdint>
#include "es/EngineCore.h"
#include "es/TurboModel.h"
#include "es/EngineSpec.h"
#include <vector>

namespace es {

struct CarSpec {
  std::vector<float> gearRatios{3.6f, 2.1f, 1.4f, 1.0f, 0.8f};
  float finalDrive = 4.1f, wheelRadius = 0.31f, mass = 1250.f;
  bool straightCut = false;   // a race box's (or a motorcycle's) teeth, and dogs in place of synchronisers
  bool inlineShafts = false;  // input and output in line through a layshaft, a gear of 1 straight through; the final drive in the axle
  float cdA = 0.65f, rollCoeff = 0.012f, brakeTorqueMax = 3000.f;  // brake: N·m at wheels
};

// One tyre's contact, from an outside physics (the race test bed), for the
// tyre sound layer. surface: 0 tarmac, 1 kerb, 2 grass, 3 gravel, 4 glued gravel, 5 snow, 6 sand, 7 mud, 8 bare rock.
struct TyreContact {
  float slipSpeed = 0;   // m/s of sliding at the contact patch
  float slipRatio = 0, slipAngle = 0;  // -, rad
  float load = 0;        // N
  float rollSpeed = 0;   // m/s of the contact patch along the road
  int surface = 0;
  float wet = 0;         // 0 dry .. 1 a standing film (sealed surfaces)
  float ridgeHeight = 0, ridgePitch = 1;  // m: a kerb's ridges, trough to crest and crest to crest; 0 none
  float stirW = 0;       // power it, and the body over it, loses to water or mud it stands in
  float thick = 0;       // that liquid: 0 water, 1 mud
};

// Blows to the body, from the same: count goes up with each, the rest is the last one's.
struct Blow {
  uint32_t count = 0;
  float speed = 0;   // m/s, closing, along the blow
  float soft = 1;    // how hard what it hit is: 1 a wall, 0.35 a tyre wall
  float scrape = 0;  // m/s, sliding along a wall now
  bool bag = false;  // the driver's airbag has fired
  uint8_t panes = 0, cracks = 0;  // toughened windows gone so far, and times the windscreen has cracked
  float steam = -1.f;  // s since the radiator burst (-1: whole)
};

// The listener's ears after a blow or a bang: how dull they are, and how loud they ring (0 .. 1 each)
struct Hearing { float dull = 0, ring = 0; };

// Rain, from the same: how much falls, how fast its drops meet the windscreen (m/s, square on), and the wipers' speed
// (sweeps a second, + going up; 0 at rest). Round the car: how much of what the rain falls on is leaves, or roofs and walls (0 .. 1).
struct RainOnCar { float mmH = 0, onScreen = 0, wiper = 0, leaves = 0, walls = 0; };

// heard from beside the road, as a television camera's microphone hears it, instead of from on or behind the car: where the car is from there,
// m, ahead, left, up, and how fast it moves from there, m/s. Its echoes are then given from there too
// near: how far the microphone is from the road at its nearest, m: it is turned up for that, once, as a crew sets it (es::Broadcast)
struct Beside { bool on = false; float x = 0, y = 0, z = 0, vx = 0, vy = 0, vz = 0, near = 5; };

struct Controls {
  float throttle = 0, brake = 0, clutch = 1;  // clutch 1 = engaged (pedal up)
  int gear = 0;                               // 0 = neutral, -1 reverse (heard, in external mode)
  bool starter = false;
  bool forced = false;                        // bypass dynamics: drive rpm/load directly
  float forcedRpm = 0, forcedLoad = 0;
  bool forcedCut = false;                     // and its fuel or spark cut as in a shift with the foot down
  // follow an outside driveline (the race test bed): crank speed and road speed
  // come from its physics; throttle and gear are taken as given; air, fuel cut and
  // turbo still run here
  bool external = false;
  float externalRpm = 0, externalSpeedMs = 0;
  float externalTorqueNm = 0;    // an electric car's motors, driving or regenerating (both together)
  float externalPower = 1.f;    // of its full power that a damaged engine still gives (EngineState::whole)
  bool externalAntiLag = false;   // it has anti-lag, switched on
  bool externalLimiter = false;   // the outside engine is at its rev limiter
  bool externalShiftCut = false;  // its gearbox's control is cutting the engine for a change up
  float externalLeftOut = 0;      // share of its cycles that traction or stability control leaves out, 0 .. 1
  bool externalRunning = true;  // false: the outside engine has stopped (no firing; the crank only turned)
  // an electric car's front and rear motors: whether each drives, and whether its wheels still turn it
  bool motorOn[2] = {true, true}, motorTurns[2] = {true, true};
  TyreContact tyres[4];  // FL, FR, RL, RR (external mode only)
  float airSpeedMs = 0, dragArea = 0;  // the air past the car, and its CdA in m² (external mode only)
  Blow blow;                           // (external mode only)
  Hearing hearing;
  RainOnCar rain;                      // (likewise)
  EchoSet echoes;                 // what the walls round it give back (external mode)
  Beside beside;                  // (external mode)
};

// Per-sample snapshot of the engine, read by every sound layer.
struct EngineState {
  double crankDeg = 0;   // 0..720
  float rpm = 0, omega = 0;
  // the crank's instantaneous speed: omega (the cycle mean, from the
  // driveline) plus the ripple each firing and compression puts on it
  float crankOmega = 0;
  float load = 0;        // trapped charge relative to atmospheric (>1 with boost)
  float manifoldPa = 101325, throttle = 0, torqueNm = 0;
  bool fuelCut = false, running = false;
  bool sparkCut = false;   // fuel metered, not fired (EngineCoreOut)
  float cutShare = 1.f;    // of the cycles, while sparkCut
  float blowerPa = 0.f;    // a supercharger's, across itself
  bool antiLag = false;
  float whole = 1.f;       // of its cycles that a damaged engine still fires: 1, all
  float retardDeg = 0;     // spark retard from MBT
  float leftOut = 0;       // of its cycles, by traction control: no fuel (a carburettor or a racing engine: no spark)
  int gear = 0;
  bool reverse = false, starter = false;
  float inputShaftOmega = 0, outputShaftOmega = 0, speedMs = 0;
  // turbo (DESIGN §6.3); zero without one
  float turboRpm = 0, boostPa = 0, turbineInPa = 0;
  TurboState turbo;
  // tyres, from an outside physics (zero without one)
  TyreContact tyres[4];
  bool motorOn[2] = {true, true}, motorTurns[2] = {true, true};
  float airSpeedMs = 0, dragArea = 0;  // likewise
  Blow blow;
  RainOnCar rain;
};

class Vehicle {
 public:
  Vehicle(const EngineSpec&, const CarSpec&, float sampleRate, const TurboSpec& = {});
  void setManifoldVolume(float m3) { core_.setManifoldVolume(m3); }
  void reset(float rpm, float speedMs, bool running, int gear = 0);
  void setControls(const Controls& c) { ctl_ = c; }
  const EngineState& step();
  const EngineState& state() const { return s_; }
  float peakTorque() const { return peakTorque_; }
  // the crank's instantaneous torque from gas pressure and reciprocating
  // inertia (Combustion::crankTorque, one sample late): its ripple about
  // the cycle mean turns the crank unevenly
  void setCrankTorque(float t) { crankTorque_ = t; }

 private:
  float wotBmep(float rpm) const { return core_.wotBmep(rpm); }
  EngineSpec e_;
  CarSpec car_;
  float dt_, vd_, peakTorque_, clutchTorque_ = 0;
  Controls ctl_;
  EngineState s_;
  EngineCore core_;
  bool locked_ = false;
  float crankTorque_ = 0, torqueMean_ = 0, ripple_ = 0;  // N·m, N·m, rad/s
  TurboModel turbo_;
  void stepTurbo();
};

}  // namespace es
