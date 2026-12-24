#pragma once
#include "es/EngineSpec.h"
#include "es/Layer.h"
#include "es/Ridges.h"
#include <cstdint>

namespace es {

class Combustion;

// Sound carried into the cabin by the car's structure, not the air (DESIGN §6.9): the engine's
// shaking force and torque ripple through its mounts, and the road through the suspension's
// bushes. The body turns force into pressure at the driver's ears, alike in both (it is all
// below a few hundred Hz). Heard only from the driver's seat.
// Not in: the electric car's motors and gears, the exhaust's hangers, the gearbox, rocking couples
// (a V6's, a cross-plane V8's), a real body's resonances, a kerb's teeth.
class Structure : public Layer {
 public:
  Structure(const EngineSpec&, float fs, const Combustion* src);  // src: null without an engine
  const char* name() const override { return "structure"; }
  void pre(const EngineState&, Network&) override;
  // pressure at the driver's ears, Pa
  float atEar() const { return gate() * out_; }
  // stiffness of the engine's mounts and the suspension's bushes, 1 a road car's; closed: a roof on
  void setCar(float mounts, float bushes, bool closed);

  static constexpr int kBands = 4;
  // one wheel's road noise at the ear in an octave (31.5 Hz · 2^band), dB re 20 uPa, in a closed road car
  static float roadDb(int band, float speedMs, int surface);
  // one wheel's tone there on a kerb's ridges, its first (es/Ridges.h)
  static float ridgeDb(float height);

 private:
  struct Mount {  // the engine on its springs: the force it passes on
    float b0 = 0, b1 = 0, b2 = 0, a1 = 0, a2 = 0, x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    void set(float hz, float fs);
    float run(float x) {
      const float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
      x2 = x1; x1 = x; y2 = y1; y1 = y;
      return y;
    }
  };
  const Combustion* src_;
  float fs_, mounts_ = 0, bushes_ = 1, body_ = 1, out_ = 0;
  Mount up_, side_, roll_;
  float hp_ = 0, lp_ = 0, hx_ = 0, hy_ = 0, ly_ = 0;  // the body's response: 30-500 Hz
  // the road
  float b0_[kBands], a1_[kBands], a2_[kBands], unit_[kBands], g_[kBands] = {};
  float x_[kBands][2] = {}, y_[3][kBands][2] = {};
  Ridges ridges_[4];
  float tone_[4] = {};
  int tick_ = 0;
  uint32_t rng_ = 0x2c1b3c6du;
};

}  // namespace es
