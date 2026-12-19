#pragma once
#include "es/IntakeSpec.h"
#include "es/Layer.h"
#include <memory>
#include <random>
#include <vector>

namespace es {

class Combustion;

// Intake (DESIGN §6.2): induction roar and throttle hiss, in a network of its own.
// Per cylinder, from IVO to IVC the piston draws on the cylinder volume, which
// fills through the inlet valve (an orifice, sin² lift) from its runner: suction
// pulses at the valve, a reversion puff at opening when the residual gas is above
// manifold pressure. Each cycle's mean flow is returned at the valve so the network
// carries only the acoustic part; the mean sets the operating point instead.
// Manifold pressure follows load (manifoldPressure); the throttle plate is a series
// resistance, its incremental value at that operating point, effectively closed once
// the flow chokes. Throttle hiss: jet noise (Lighthill, efficiency 1e-4·M⁵) injected
// at the throttle. The snorkel mouth radiates inside the engine bay.
// Reads cylinder pressure at IVO from the Combustion layer, which must run first.
class Intake : public Layer {
 public:
  Intake(const EngineSpec&, const IntakeSpec&, float fs, int oversample, const Combustion* src,
         uint32_t seed = 11);
  ~Intake() override;
  const char* name() const override { return "intake"; }
  void pre(const EngineState&, Network&) override;
  int pointCount() const override { return 1; }
  float pointOut(int) const override { return out_; }
  RadiatorTap pointTap(int) const override;
  const Network& network() const { return *net_; }
  Network& network() { return *net_; }  // the turbo injects at the compressor
  float throttleResistance() const { return R_; }

 private:
  struct Cyl {
    double prevLocal = 0;
    float pc = 0;     // cylinder gauge pressure re manifold, during the intake stroke
    float V = 0;
    float meanU = 0;  // mean valve flow into the runner (negative)
    bool open = false;
  };
  EngineSpec e_;
  const Combustion* src_;
  std::unique_ptr<Network> net_;
  float fs_, dt_, valveArea_, pistonArea_, throttleArea_, Zbody_;
  std::vector<float> fire_;
  std::vector<Cyl> cyl_;
  float R_ = 0, meanA_ = 0, rA_ = 0;
  float hp_ = 0, lp_ = 0, hpX_ = 0;  // hiss shaping
  std::minstd_rand rng_;
  float out_ = 0;
  bool started_ = false;
};

}  // namespace es
