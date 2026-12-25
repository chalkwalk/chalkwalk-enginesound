#pragma once
#include "es/Layer.h"
#include <cstdint>

namespace es {

// Water and liquid mud stirred up at each wheel (the race's fords and bogs). Water sounds by the air it takes in: each bubble rings
// at Minnaert's frequency, 3.26 m/s over its radius, and dies away. How many there are of each size is measured in breaking waves:
// as r^-10/3 above 1 mm and r^-3/2 below (Deane and Stokes, Nature 418, 2002). How loud: a share of the power the car loses to the
// liquid (TyreContact::stirW) comes out as sound, a prior. Silent without an outside physics, or on dry ground.
class Splash : public Layer {
 public:
  explicit Splash(float fs);
  const char* name() const override { return "splash"; }
  void pre(const EngineState&, Network&) override;
  int pointCount() const override { return 4; }
  float pointOut(int i) const override { return out_[i]; }
  RadiatorTap pointTap(int i) const override { return {i < 2 ? 1.3f : -1.3f, i % 2 == 0 ? 0.85f : -0.85f, 0.4f, false, true}; }

  static constexpr float kEfficiency = 1e-7f;  // sound power over the power lost in water (prior); a third of it in mud
  static float hz(float radius) { return 3.26f / radius; }
  static float decay(float radius);  // 1/s

 private:
  static constexpr int kVoices = 24, kSizes = 256;
  struct Bubble { float y1 = 0, y2 = 0, a1 = 0, a2 = 0; int left = 0; };
  struct Wheel { Bubble b[kVoices]; float power = 0; int next = 0, live = 0; };
  float uniform() { rng_ = rng_ * 1664525u + 1013904223u; return float(rng_ >> 8) * (1.f / 16777216.f); }
  float fs_;
  uint32_t rng_ = 0x2b7e1516u;
  float size_[2][kSizes];  // radii (m), each as likely as the next: water's, mud's
  float energy_[2];        // a bubble's mean energy, of 1 Pa for 10 mm, Pa² s
  Wheel w_[4];
  float out_[4] = {};
};

}  // namespace es
