#pragma once
#include "es/Layer.h"

namespace es {

// An electric drivetrain's own sound, from its geometry and what it is doing (no added sound):
//  - Electromagnetic: the air gap's radial (Maxwell) stress pulls on the stator. With p pole pairs
//    it repeats 2p times a turn, so its orders are multiples of 2p; those that are also multiples
//    of 6p act in phase all round (the breathing mode) and radiate best, the slot order most
//    (8 poles and 48 slots: 8, 16, 24, 32 and 48). Part comes from the magnets alone (heard
//    coasting), part grows with torque.
//  - Inverter: PWM current ripple against the magnets' field gives in-phase forces at the
//    switching frequency +- 3 electrical orders and at twice it (and +- 2 orders), with the
//    Bessel amplitudes of the modulation depth, which follows speed up to the base speed.
//  - Gears: transmission error at each mesh's tooth-passing order and its harmonics, with load,
//    and sidebands a shaft order either side from runout.
// All of it is heard through the housings' resonances. Orders and frequencies follow from the
// spec; the levels, modes and damping are priors (A2), ~80 dB at 1 m flat out.
class Motor : public Layer {
 public:
  Motor(const EngineSpec&, float fs);
  const char* name() const override { return "motor"; }
  void pre(const EngineState&, Network&) override;
  int pointCount() const override { return 2; }  // front and rear drive units
  float pointOut(int i) const override { return out_[i]; }
  RadiatorTap pointTap(int i) const override { return {i == 0 ? 1.35f : -1.35f, 0.f, 0.35f, true}; }

 private:
  static constexpr int kEm = 7, kPwm = 5, kGear = 8, kModes = 4;
  struct Mode { float b0 = 0, a1 = 0, a2 = 0, y1 = 0, y2 = 0, g = 0; };
  struct Unit {
    double shaft = 0;               // turns of the motor, 0..1 over a whole gear cycle
    double carrier = 0;             // turns of the switching clock
    double inter = 0;               // turns of the intermediate shaft
    float pwmHz = 0, torqueShare = 0;
    float torque = 0;               // smoothed share of the peak, signed
    float turns = 1, on = 1;        // smoothed: joined to its wheels, its inverter switching
    float emA[kEm] = {}, pwmA[kPwm] = {}, gearA[kGear] = {};
    Mode modes[kModes];
  };
  void amplitudes(Unit&, float shaftHz);
  MotorSpec m_;
  float fs_, k_;
  int count_ = 0;
  Unit u_[2];
  float out_[2] = {};
};

}  // namespace es
