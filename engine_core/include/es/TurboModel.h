#pragma once
#include "es/EngineSpec.h"

namespace es {

// Turbocharger specification (DESIGN §6.3): deliberately no compressor or turbine maps.
struct TurboSpec {
  bool fitted = false;
  float compressorDiameter = 0.05f;  // m: inertia (∝ D⁵), flow and boost scale
  float turbineAR = 0.6f;            // turbine housing A/R: nozzle area, restriction, spool
  int mainBlades = 6, splitterBlades = 6;
  float wastegateBoostPa = 80000.f;  // boost ceiling (gauge)
  bool blowOffValve = true;          // vents to atmosphere on lift-off
};

// What the turbo is doing; all zero for an engine without one.
struct TurboState {
  float omega = 0;           // shaft, rad/s
  float chargePa = 101325;   // absolute pressure after the compressor (and intercooler)
  float turbineInPa = 0;     // gauge, before the turbine
  float turbineInK = 300;    // exhaust temperature at the turbine
  float exhaustKgS = 0;      // through the turbine wheel (wastegate flow excluded)
  float compressorKgS = 0, compressorW = 0;  // flow negative in surge
  float wastegate = 0;       // 0..1 open
  float bovKgS = 0;          // vented by the blow-off valve
};

// What a blow-off valve lets out, and from what pressure (absolute).
struct Vent { float kgS = 0, chargePa = 101325.f; };

// Its sound at 1 m: the noise of a jet (DESIGN §6.3), a band about its Strouhal pitch.
class VentJet {
 public:
  void set(const Vent&, float fs);  // now and then
  bool silent() const { return scale_ <= 1e-20f; }
  float next(float white) {  // white: noise of rms 1
    const float y = b0_ * (white - x2_) - a1_ * y1_ - a2_ * y2_;
    x2_ = x1_; x1_ = white; y2_ = y1_; y1_ = y;
    return silent() ? 0.f : scale_ * y;
  }
 private:
  float b0_ = 0, a1_ = 0, a2_ = 0, x1_ = 0, x2_ = 0, y1_ = 0, y2_ = 0, scale_ = 0;
};

// Mean-value turbocharger: I·dω/dt = (P_turbine − P_compressor − P_friction)/ω.
// Compressor: Euler work ψ·U² (ψ = 0.9) at a fixed-shape efficiency in the flow
// coefficient gives the pressure rise it can hold at tip speed U. Flow and charge
// pressure are dynamic (Greitzer): the compressor duct's inertance against the
// charge volume, drained by the engine and the blow-off valve. Closing the throttle
// with no blow-off valve drops the flow onto the characteristic's rising branch and
// it surges: the flow reverses, the charge empties, the flow recovers, repeat.
// Turbine: an isentropic nozzle (area from A/R and wheel size) passing the exhaust
// flow sets the inlet pressure; power = η_t·ṁ·cp·T·(1 − (p_out/p_in)^((γ−1)/γ)).
// Wastegate: a parallel port (up to 2× the nozzle area); its actuator is a spring
// (proportional, opening from 0.65 × the set boost over 1.5 × it) trimmed by
// closed-loop ECU control (integral, 0.3 s, active above 0.6 × the set boost so it
// does not wind up while spooling), so boost settles at the set value.
// Blow-off valve: opens on a closed throttle with boost, vents the charge.
// Flow and charge pressure every sample; turbine, shaft and wastegate every 16.
class TurboModel {
 public:
  TurboModel(const TurboSpec&, const EngineSpec&, float fs);
  // engineKgS: air into the cylinders; load: trapped charge re atmospheric
  void step(float engineKgS, float load, float rpm, bool throttleClosed, bool fuelCut, float gasK = 0.f);  // gasK: before the turbine; 0: as the load says
  const TurboState& state() const { return s_; }
  bool fitted() const { return spec_.fitted; }
  void reset();
  float inertia() const { return inertia_; }

 private:
  void update(float dt, float engineKgS, float load, float rpm, float absKgS, float compW, bool fuelCut, float gasK);
  float compressorRise(float mc, float U) const;
  TurboSpec spec_;
  float redline_, fs_, inertia_, nozzleArea_, bovArea_, inducerArea_, chargeVolume_;
  float dpHold_ = 0, etaC_ = 0.7f, absSmooth_ = 0;
  TurboState s_;
  bool bovOpen_ = false;
  float wgInt_ = 0;
  int count_ = 0;
  float accKgS_ = 0, accLoad_ = 0, accRpm_ = 0, accAbsKgS_ = 0, accW_ = 0;
};

}  // namespace es
