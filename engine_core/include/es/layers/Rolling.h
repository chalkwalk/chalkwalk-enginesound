#pragma once
#include "es/Layer.h"
#include "es/Ridges.h"
#include <cstdint>

namespace es {

// Tyres rolling (the race): the tread and air-pumping roar of a car that is not
// sliding (`Tyres` has the slides). Silent
// without an outside physics.
// Level and spectrum are the EU road noise method's for a light vehicle
// (CNOSSOS-EU, Directive 2021/1226, table F-1): sound power per octave band
// A + B·lg(v / 70 km/h), on its reference dry asphalt, 20-130 km/h (carried on
// past that here). A quarter goes to each wheel on the road; pressure at 1 m is
// the power less 8 dB, a source on a hard plane.
// Gravel and grass shift that spectrum (DESIGN §6.8): gravel +3 dB(A), measured, more
// below 1 kHz, its stones rattling; grass -3 dB(A), a prior, without the tread's slap.
// Each wheel sounds its own surface. A wet road hisses above 600 Hz; a kerb's ridges
// sound at the rate they are met (es/Ridges.h). Not in: tread patterns, width, load.
class Rolling : public Layer {
 public:
  explicit Rolling(float fs);
  const char* name() const override { return "rolling"; }
  void pre(const EngineState&, Network&) override;
  int pointCount() const override { return 4; }
  float pointOut(int i) const override { return out_[i]; }
  RadiatorTap pointTap(int i) const override { return {i < 2 ? 1.3f : -1.3f, i % 2 == 0 ? 0.78f : -0.78f, 0.05f, false, true}; }

  static constexpr int kBands = 8;
  // the whole car's sound power in a band (63 Hz · 2^b), dB re 1 pW
  static float powerDb(int band, float speedMs, int surface = 0, float wet = 0.f);
  // one wheel's tone on a kerb's ridges, its first, dB re 20 uPa at 1 m
  static float ridgeDb(float speedMs, float height);

 private:
  struct Wheel {
    float x[kBands][2] = {}, y[3][kBands][2] = {};  // three band-passes in a row, per band
    float g[kBands] = {}, on = 0, stones = 0, tone = 0;
    Ridges ridges;
  };
  float fs_, stoneDecay_, v_ = 0;
  int tick_ = 0;
  uint32_t rng_ = 0x51f15e5u;
  float b0_[kBands], a1_[kBands], a2_[kBands], unit_[kBands];
  Wheel w_[4];
  float out_[4] = {};
};

}  // namespace es
