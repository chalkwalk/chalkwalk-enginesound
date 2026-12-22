#pragma once
#include "es/Layer.h"
#include <cstdint>

namespace es {

// Air rushing past the car (the race): turbulence shed at the windscreen
// pillars and mirrors, one source a side, from the air speed an outside
// physics reports (EngineState::airSpeedMs). Silent without one.
//  - Loudness: p² ∝ U^6.3, the far-field law measured on ten cars in a wind
//    tunnel (SAE 2015-01-1531; 5.7 at the driver's ear; a dipole's is 6), and
//    ∝ the drag area (a prior: more separated flow makes more noise).
//  - Spectrum: broadband, 100 Hz - 3 kHz at motorway speed, sliding up in
//    proportion to the speed (a constant Strouhal number).
//  - Gusts: the air speed wanders ~4% over eddies of ~10 m (priors).
// Level (prior, A2: no measured figure found): each side 84 dB at 1 m at
// 130 km/h on 0.65 m² of drag area.
class Wind : public Layer {
 public:
  explicit Wind(float fs);
  const char* name() const override { return "wind"; }
  void pre(const EngineState&, Network&) override;
  int pointCount() const override { return 2; }
  float pointOut(int i) const override { return out_[i]; }
  RadiatorTap pointTap(int i) const override { return {0.5f, i == 0 ? 0.8f : -0.8f, 1.0f, false}; }

  // rms pressure at 1 m of one side, Pa
  static float level(float airSpeedMs, float dragArea);

 private:
  struct Side {
    float hp = 0, lp1 = 0, lp2 = 0;   // the band's filters
    float gust = 0, gust2 = 0;
    float aH = 0, aL1 = 0, aL2 = 0, gain = 0;  // set every 32 samples
  };
  float fs_, u_ = 0;  // the air speed, smoothed (the game sends it once a frame)
  int tick_ = 0;
  uint32_t rng_ = 0x2468aceu;
  Side side_[2];
  float out_[2] = {};
  float noise();
};

}  // namespace es
