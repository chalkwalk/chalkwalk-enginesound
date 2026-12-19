#pragma once
#include "es/Layer.h"
#include <cstdint>
#include <random>
#include <vector>

namespace es {

// Absolute manifold pressure (Pa) for an engine load in 0..1: the charge
// trapped at IVC (closed throttle ≈ 0.25 atm). Shared by combustion and intake.
inline float manifoldPressure(float load) { return (load > 0.25f ? load : 0.25f) * 101325.f; }

struct CombustionParams {
  float covIdle = 0.08f, covLoad = 0.02f;  // cycle-to-cycle variation of burn strength
  bool afterfire = false;
  float richness = 0.5f;                   // afterfire probability on overrun
  float noise = 1.f;                       // valve flow-noise scale
  // fixed cylinder-to-cylinder charge difference (standard deviation): air
  // distribution between runners (1-3% measured on a V6, SAE 630485) and
  // injector flow tolerance (up to ±5%, US 7,926,330). Prior: 2%.
  float cylinderTrim = 0.02f;
  uint32_t seed = 1;
};

// Combustion and exhaust blowdown (DESIGN §6.1). Per cylinder: compression and
// a Wiebe burn give the in-cylinder pressure; from EVO the exhaust valve opens
// (sin² lift) and the cylinder empties through it into its header as a Norton
// source, its pressure updated from the valve flow and piston motion. Pulse
// shape, amplitude and brightness follow load and rpm from that physics.
class Combustion : public Layer {
 public:
  Combustion(const EngineSpec&, float fs, CombustionParams = {});
  const char* name() const override { return "combustion"; }
  void pre(const EngineState&, Network&) override;
  void post(const EngineState&, Network&) override;
  void setParams(const CombustionParams& p) { prm_ = p; }
  // Absolute in-cylinder pressure (Pa) as of the last pre(); other layers read it.
  float cylinderPressure(int c) const { return cyl_[c].P; }
  // Torque on the crank as of the last pre() (N·m): each cylinder's gauge
  // pressure times dV/dθ, and the reciprocating parts' inertia, −m·ω²·x′·x″
  float crankTorque() const { return crankTorque_; }
  // Debug: gauge pressure at EVO of the last cycles of cylinder 0 (ring).
  const std::vector<float>& evoLog() const { return evoLog_; }

 private:
  struct Cyl {
    double prevLocal = 0;
    float P = 101325.f;     // absolute in-cylinder pressure
    float V = 0;
    float burnScale = 1, burnStart = 0, burnDeg = 40.f;
    float Pc = 0;           // compression reference: pressure at TDC, motored
    float Pivc = 101325.f;  // pressure when the inlet valve closed
    bool fueled = true, open = false;
    float Yv = 0, noiseLp = 0;
    float trimDraw = 0;     // this cylinder's unit normal draw for cylinderTrim
  };
  float valveLift(float local) const;  // 0..1
  float gauss();
  float uni();

  EngineSpec e_;
  CombustionParams prm_;
  float fs_, dt_;
  std::vector<float> fire_;
  std::vector<Cyl> cyl_;
  float dv_, portArea_, refill_ = 0;
  float crankTorque_ = 0, recipMass_ = 0, pistonArea_ = 0;
  std::minstd_rand rng_;
  std::vector<float> evoLog_;
  // afterfire
  int afterBursts_ = 0;
  float afterEnv_ = 0, afterDecay_ = 0, afterAmp_ = 0, afterWait_ = 0;
  bool prevCut_ = false;
};

}  // namespace es
