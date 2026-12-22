#pragma once
#include "es/Layer.h"
#include <cstdint>

namespace es {

// Tyres rolling on tarmac (the race): the tread and air-pumping roar of a car
// that is not sliding (`Tyres` has the slides, grass and gravel). Silent
// without an outside physics.
// Level and spectrum are the EU road noise method's for a light vehicle
// (CNOSSOS-EU, Directive 2021/1226, table F-1): sound power per octave band
// A + B·lg(v / 70 km/h), on its reference dry asphalt, 20-130 km/h (carried on
// past that here). A quarter goes to each wheel on the road; pressure at 1 m is
// the power less 8 dB, a source on a hard plane.
// Not in: wet roads, kerb rumble, tread patterns, width, load.
class Rolling : public Layer {
 public:
  explicit Rolling(float fs);
  const char* name() const override { return "rolling"; }
  void pre(const EngineState&, Network&) override;
  int pointCount() const override { return 4; }
  float pointOut(int i) const override { return out_[i]; }
  RadiatorTap pointTap(int i) const override { return {i < 2 ? 1.3f : -1.3f, i % 2 == 0 ? 0.78f : -0.78f, 0.05f, false}; }

  static constexpr int kBands = 8;
  // the whole car's sound power in a band (63 Hz · 2^b), dB re 1 pW
  static float powerDb(int band, float speedMs);

 private:
  struct Wheel {
    float x[kBands][2] = {}, y[3][kBands][2] = {};  // three band-passes in a row, per band
    float g[kBands] = {}, on = 0;
  };
  float fs_, v_ = 0;
  int tick_ = 0;
  uint32_t rng_ = 0x51f15e5u;
  float b0_[kBands], a1_[kBands], a2_[kBands], unit_[kBands];
  Wheel w_[4];
  float out_[4] = {};
};

}  // namespace es
