#pragma once
#include "es/Layer.h"
#include <utility>
#include <vector>

namespace es {

// The gearbox and the final drive, from their geometry and what passes through them (DESIGN §6.15):
//  - Whine: each pair of teeth in mesh sounds at teeth times shaft speed, its harmonics, and a shaft order either side.
//    How loud is Masuda's equation (dB(A) at 1 m, from helix angle, ratio, contact ratio, the teeth's speed and the power
//    they carry; within 5 dB of measured gears). Straight-cut teeth for a race box, and for reverse in any.
//  - Clunk: the driveline's lash taken up when the torque turns round, and a gear's dogs or its synchroniser's last step.
//  - The starter: its pinion on the flywheel's ring, its own reduction gear, straining at each compression.
// An electric car's gears are in Motor.
class Gearbox : public Layer {
 public:
  Gearbox(const EngineSpec&, const CarSpec&, float fs);
  const char* name() const override { return "gearbox"; }
  void pre(const EngineState&, Network&) override;
  int pointCount() const override { return 1; }
  float pointOut(int) const override { return out_; }
  RadiatorTap pointTap(int) const override { return {0.6f, 0.f, 0.35f, true}; }

  // two wheels' teeth for a ratio, about `sum` together, with no common divisor (so that they wear evenly)
  static std::pair<int, int> teeth(float ratio, int sum);
  // Masuda's equation: dB(A) at 1 m. helix in degrees; v: m/s at the pitch circle; W: watts carried
  static float masudaDb(float helixDeg, float ratio, float v, float watts);

 private:
  static constexpr int kMeshes = 3, kTones = 5, kModes = 6;
  struct Mesh { int z = 0; float ratio = 1, helix = 0; double turns = 0; float hz = 0, shaftHz = 0, amp[kTones] = {}, want[kTones] = {}; };
  struct Mode { float re = 0, im = 0, c = 1, s = 0, r = 0, hz = 0, q = 1, tau = 0; };
  float casing(float hz) const;           // how much more or less it passes at one frequency
  void setMesh(Mesh&, int z, float ratio, float helixDeg, float shaftHz, float watts);
  void knock(float joules, int from);     // a blow inside: rings the casing's modes from this one up
  EngineSpec e_;
  CarSpec car_;
  float fs_, out_ = 0, peakW_ = 1;
  Mesh m_[kMeshes];
  Mode modes_[kModes];
  std::vector<int> teeth_;                // each gear's driving wheel
  int final_ = 1, count_ = 0, gear_ = 0;
  bool reverse_ = false, starting_ = false;
  float lash_ = 0, lashV_ = 0;            // rad and rad/s at the crank, across the driveline's play
  float start_ = 0;                       // the starter's motor, 1 at cranking speed
  double ring_ = 0, planet_ = 0;
  float startHz_ = 0;
};

}  // namespace es
