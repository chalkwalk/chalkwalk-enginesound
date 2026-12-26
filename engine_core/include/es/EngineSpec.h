#pragma once
#include <cmath>
#include <string>
#include <vector>

namespace es {

enum class Layout { Inline, V, Flat, Single };

// Valve events in crank degrees after the cylinder's firing TDC.
struct ValveTiming {
  float evoDeg = 130, evcDeg = 370, ivoDeg = 350, ivcDeg = 590;
};

// How fuel reaches the cylinders and what the engine's control does with it
// (DESIGN §6.1.1). This decides whether, why and when unburnt fuel reaches the
// exhaust: it is part of the engine's specification, not a "pops" setting.
enum class FuelSystem { Carburettor, Port, Direct };
enum class CutMode { Fuel, Spark };  // what a rev limiter cuts
struct FuelSpec {
  FuelSystem system = FuelSystem::Port;
  // injection only: the ECU stops the fuel on overrun (a carburettor cannot)
  bool overrunCut = true;
  // a tuned "pops" map: fuel kept on overrun and the spark retarded this many
  // degrees from MBT, so the burn is still going when the exhaust valve opens
  float overrunRetardDeg = 0;
  CutMode limiter = CutMode::Fuel;
  // how it changes up: the throttle held open and the engine cut for the change by its control (a racing or automated box), or
  // the driver's foot lifted (a manual one)
  bool heldShift = false;
  // the fuel film on the port and manifold walls (Aquino, SAE 810494, the "x-tau"
  // model): the fraction X of the metered fuel that lands on the wall, and the
  // time the film takes to evaporate. Negative: the system's default.
  float filmX = -1, filmTauS = -1;
  std::string source;  // where this engine's fuel system and strategy come from
};
// The wall-film defaults per system (DESIGN §6.1.1).
float filmFraction(const FuelSpec&);
float filmTau(const FuelSpec&);

// An electric drivetrain in the engine's place: two motors (front and rear), each through its own
// two-stage single-speed reduction, geared alike. Torque and power are for both together, at the
// motors' shafts. redlineRpm is their top speed; the cylinder fields are not used.
struct MotorSpec {
  bool fitted = false;
  float peakTorque = 700.f, peakPowerW = 400e3f;
  // past this speed the windings' voltage, no longer the battery, sets the limit, and power falls as
  // (fadeRpm / rpm)^fadePower; 0: never
  float fadeRpm = 0.f, fadePower = 1.f;
  float powerAt(float rpm) const { return fadeRpm > 0.f && rpm > fadeRpm ? peakPowerW * std::pow(fadeRpm / rpm, fadePower) : peakPowerW; }
  float limiterBandRpm = 200.f;   // the drive is faded out over this much below the redline
  float liftRegenNm = 90.f;       // braking torque with the pedal released
  float frontShare = 0.4f;
  int polePairs = 4, slots = 48;
  int z1 = 23, z2 = 71, z3 = 22, z4 = 77;  // teeth: motor pinion, its wheel, second pinion, final wheel
  float pwmFrontHz = 8000.f, pwmRearHz = 10000.f;
  std::string source;
  float reduction() const { return float(z2) / float(z1) * float(z4) / float(z3); }
};

// A Roots blower on a belt from the crank, the throttle before it and a bypass round it that opens as the throttle shuts (DESIGN §6.16)
struct SuperchargerSpec {
  bool fitted = false;
  int lobes = 3;                  // on each of its two rotors
  float displacement = 1.475e-3f; // m³ a turn (90 cubic inches)
  float ratio = 2.f;              // its turns to the crank's
  float delivery = 0.95f;         // the share of that it passes on, fast
  std::string source;
};
struct Blown { float fill = 1.f, pressurePa = 0.f; };  // the charge's density against the air's, and its pressure over it (gauge)

struct EngineSpec {
  Layout layout = Layout::Inline;
  int cylinders = 4;
  float bankAngleDeg = 0;          // V: included angle; Flat: 180
  std::vector<float> crankPinDeg;  // per cylinder: angle of its crank pin
  std::vector<int> firingOrder;    // 1-based cylinder numbers
  std::vector<int> bank;           // 0/1 per cylinder
  float bore = 0.086f, stroke = 0.086f, conRod = 0.145f;  // m
  float compressionRatio = 10.f;
  ValveTiming valves;
  float redlineRpm = 7000, idleRpm = 850;
  float inertia = 0.15f;           // kg·m², crank + flywheel + rotating parts
  // full-load brake mean effective pressure at its peak (Pa): ~1.1 MPa for a
  // road engine, ~1.3 MPa for a sporting one (a 690 cc road single's 74 N·m)
  float peakBmep = 1.1e6f;
  // where on the rev range (a fraction of the redline) the full-load mean
  // pressure peaks: ~0.6 for a road engine; a racing engine tuned for power
  // near its redline peaks later (~0.8)
  float peakBmepAt = 0.6f;
  FuelSpec fuel;
  MotorSpec motor;
  SuperchargerSpec supercharger;
};

Blown blown(const EngineSpec&, float rpm);  // with the throttle open; {1, 0} without a blower

// Angle of each cylinder's bore axis (deg), from layout, bank and bank angle.
float boreAxisDeg(const EngineSpec&, int cyl);

// Firing-TDC crank angle (0..720) of each cylinder (index = cylinder-1), with
// cylinder firingOrder[0] at 0. A piston is at TDC when crank angle equals
// rot·(boreAxis − pin) mod 360; each happens twice per cycle and the firing
// order picks which one. Both rotation directions are tried; the most even
// realisable result wins. Empty if the order cannot be realised.
std::vector<float> firingAngles(const EngineSpec&);

float displacement(const EngineSpec&);                        // m³, total
float cylinderVolume(const EngineSpec&, float crankDegATDC);  // m³, one cylinder
// the volume and its first two derivatives by crank angle (m³, m³/rad, m³/rad²)
struct VolumeSlope { float v, dv, d2v; };
VolumeSlope cylinderVolumeSlope(const EngineSpec&, float crankDegATDC);

}  // namespace es
