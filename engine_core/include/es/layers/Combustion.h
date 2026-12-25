#pragma once
#include "es/Afterburn.h"
#include "es/ExhaustSpec.h"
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
// A damaged engine (EngineState::whole) misses: as many of its cycles as it has lost power, in as few cylinders as that takes, side by
// side from the front of the first bank, as when a gasket goes between them and water gets in (which ones: a prior). They
// are fed all the same, and what they do not burn goes on into the exhaust (Afterburn).
class Combustion : public Layer {
 public:
  Combustion(const EngineSpec&, float fs, CombustionParams = {}, const ExhaustSpec& = {});
  const char* name() const override { return "combustion"; }
  void pre(const EngineState&, Network&) override;
  void post(const EngineState&, Network&) override;
  void setParams(const CombustionParams& p) { prm_ = p; }
  // Absolute in-cylinder pressure (Pa) as of the last pre(); other layers read it.
  float cylinderPressure(int c) const { return cyl_[c].P; }
  // Torque on the crank as of the last pre() (N·m): each cylinder's gauge
  // pressure times dV/dθ, and the reciprocating parts' inertia, −m·ω²·x′·x″
  float crankTorque() const { return crankTorque_; }
  float recipMass() const { return recipMass_; }  // kg, one piston and its share of the rod
  // N, on the block from the reciprocating parts' inertia, all cylinders, upright and sideways
  float shakeUp() const { return shakeUp_; }
  float shakeSide() const { return shakeSide_; }
  // Debug: gauge pressure at EVO of the last cycles of cylinder 0 (ring).
  const std::vector<float>& evoLog() const { return evoLog_; }
  // cycles since construction: fired, misfired lean, rich, by dilution, spark cut
  struct CycleCounts { long fired = 0, lean = 0, rich = 0, diluted = 0, spark = 0, noFuel = 0, hurt = 0; };
  const CycleCounts& cycles() const { return counts_; }
  // the exhaust's unburnt fuel and its pops (DESIGN §6.1.1)
  Afterburn& afterburn() { return after_; }
  const Afterburn& afterburn() const { return after_; }

 private:
  struct Cyl {
    double prevLocal = 0;
    float P = 101325.f;     // absolute in-cylinder pressure
    float V = 0;
    float burnScale = 1, burnStart = 0, burnDeg = 40.f;
    float mbtStart = 0, xp = 0;  // where an MBT spark would start; linear burn progress
    float heat = 0;         // heat released so far, as the pressure it leaves (1 = a whole MBT burn)
    float Pc = 0;           // compression reference: pressure at TDC, motored
    float Pivc = 101325.f;  // pressure when the inlet valve closed
    bool open = false;
    float Yv = 0, noiseLp = 0;
    float mass = 0;         // gas in the cylinder while the exhaust valve is open, kg
    float trimDraw = 0;     // this cylinder's unit normal draw for cylinderTrim
    // this cycle's charge (decided at IVC) and the fuel film on its port walls
    float air = 0, fuel = 0, residual = 0, film = 0;
    bool fired = false;
  };
  // Valve lift, 0..1. Published timings are taken at 0.006 in of lift, not at the seat (SAE
  // J604), and a cam is 42-60 deg shorter at 0.050 in (270 vs 210-228): both fit sin^1.7
  // with the seats a further 0.034 of the timed duration out at each end.
  static float lift(float local, float opens, float closes);
  float gauss();
  float uni();

  EngineSpec e_;
  CombustionParams prm_;
  float fs_, dt_;
  std::vector<float> fire_;
  std::vector<int> ill_;  // the order in which damage takes the cylinders
  std::vector<Cyl> cyl_;
  float dv_, portArea_, inletArea_ = 0, evo_ = 0, evc_ = 0;  // seat to seat, deg
  float refill_ = 0, exhaustKgS_ = 0, flowAlpha_ = 0;
  std::vector<float> axisUp_, axisSide_;  // each bore's direction
  float shakeUp_ = 0, shakeSide_ = 0;
  float crankTorque_ = 0, recipMass_ = 0, pistonArea_ = 0;
  std::minstd_rand rng_;
  std::vector<float> evoLog_;
  Afterburn after_;
  CycleCounts counts_;
  float filmX_, filmTau_;
};

}  // namespace es
