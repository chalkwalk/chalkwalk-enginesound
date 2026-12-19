#pragma once
#include <vector>

namespace es {

enum class Layout { Inline, V, Flat, Single };

// Valve events in crank degrees after the cylinder's firing TDC.
struct ValveTiming {
  float evoDeg = 130, evcDeg = 370, ivoDeg = 350, ivcDeg = 590;
};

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
};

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
