#pragma once
#include "es/IntakeSpec.h"
#include "es/Layer.h"
#include "es/TurboModel.h"
#include <random>

namespace es {

class Intake;

// Turbo sound (DESIGN §6.3), from the shaft model in the vehicle (EngineState::turbo):
//  - whine: main and full (main + splitter) blade-pass tones and a weak shaft order,
//    injected as volume velocity at the compressor in the intake network, with a
//    share at the turbine in the exhaust ("the drone hitting the physical model").
//    Tonal power 1e-5·M_tip²·P_compressor.
//  - whoosh: compressor broadband noise, the tones' power again over 1-12 kHz.
//  Whine and whoosh levels are set against the Supra dyno reference (tone 12 dB over
//  the broadband in its 400 Hz), and the shaft jitters 0.34 % as there.
//  - turbine: a series resistance in the exhaust at the turbine's operating point
//    (secant, (p_in − p_atm)/Q, so the static back pressure is right).
//  - surge (no blow-off valve): the compressor flow's departure from its mean, at the
//    compressor in the intake network.
//  - blow-off valve: a jet vented to atmosphere in the engine bay (point source).
class Turbo : public Layer {
 public:
  Turbo(const TurboSpec&, const IntakeSpec&, float fs, Intake* intake, uint32_t seed = 23);
  const char* name() const override { return "turbo"; }
  void pre(const EngineState&, Network& exhaust) override;
  int pointCount() const override { return 1; }
  float pointOut(int) const override { return out_; }
  RadiatorTap pointTap(int) const override { return {1.0f, -0.35f, 0.6f, true}; }
  bool feeds(int layer) const override { return spec_.fitted && (layer == 0 || layer == 2); }

 private:
  float noise();
  TurboSpec spec_;
  Intake* intake_;
  float fs_, ductY_;
  double phMain_ = 0, phFull_ = 0, phShaft_ = 0;
  float R_ = 0, rA_;
  float whooshHp_ = 0, whooshX_ = 0, whooshLp_ = 0, hpA_, lpA_;
  float jit_ = 0, jitA_, jitNorm_ = 1, bandNorm_ = 1;
  float meanKgS_ = 0, meanA_;  // compressor flow, 0.2 s mean (surge is the departure)  // shaft jitter; unit-rms scaling
  // blow-off band-pass (RBJ), updated every 32 samples
  float b0_ = 0, a1_ = 0, a2_ = 0, x1_ = 0, x2_ = 0, y1_ = 0, y2_ = 0, bovScale_ = 0;
  int count_ = 0;
  bool started_ = false;
  std::minstd_rand rng_;
  float out_ = 0;
};

}  // namespace es
