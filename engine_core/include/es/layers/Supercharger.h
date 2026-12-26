#pragma once
#include "es/EngineSpec.h"
#include "es/Layer.h"
#include "es/layers/Intake.h"

namespace es {

// A Roots blower's whine (DESIGN §6.16): each of its 2 N pockets a turn opens to the pressure ahead and is filled from there at a
// stroke, and its flow in is not quite even. Heard from the intake's mouth, the blower drawing through it.
class Supercharger : public Layer {
 public:
  Supercharger(const EngineSpec& e, float fs, Intake* intake) : spec_(e.supercharger), intake_(intake), fs_(fs) {}
  const char* name() const override { return "supercharger"; }
  void pre(const EngineState&, Network&) override;
  bool feeds(int layer) const override { return spec_.fitted && layer == 2; }

 private:
  SuperchargerSpec spec_;
  Intake* intake_;
  float fs_, flow_ = 0.f, dp_ = 0.f;
  double phase_ = 0.;
};

}  // namespace es
