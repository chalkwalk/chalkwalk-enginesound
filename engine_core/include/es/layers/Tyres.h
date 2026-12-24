#pragma once
#include "es/Layer.h"
#include <cstdint>

namespace es {

// Tyres (race test bed): squeal, scrub and off-track noise from each tyre's
// contact, as reported by an outside physics (EngineState::tyres). Silent
// without one.
//  - Squeal: tread-block stick-slip near and past the grip peak, a quasi-tonal
//    line near 0.9 kHz (with weaker harmonics) that wanders with the slide.
//    It sets in at the grip peak (slip ratio 0.12 or slip angle 8.5°), full a
//    third past it, and gives way to broadband scrub in a full slide.
//  - Scrub: broadband sliding noise (above 300 Hz), with the slip speed, once
//    the tyre is past its peak: below it the patch mostly grips and the sliding
//    at its trailing edge is the squeal's stick-slip, not a slide.
//  - Grass and gravel: no squeal; a swish (grass) or crunch (gravel) with speed.
// Levels are priors (A2): full squeal ~94 dB at 1 m per tyre at nominal load,
// so four squealing tyres give ~83 dB at 7.5 m, near pass-by figures of
// ~85 dB(A) with squeal; to calibrate against a reference recording.
class Tyres : public Layer {
 public:
  explicit Tyres(float fs);
  const char* name() const override { return "tyres"; }
  void pre(const EngineState& s, Network&) override { next(s.tyres); }
  void next(const TyreContact* four);  // (a sample on: another car's have no engine model with them)
  bool silent(const TyreContact* four) const;  // nothing sounding, and nothing about to
  int pointCount() const override { return 4; }
  float pointOut(int i) const override { return out_[i]; }
  RadiatorTap pointTap(int i) const override;

  // the squeal's and the scrub's drives for a contact (0..1): exposed for tests
  static float squealDrive(const TyreContact&);
  static float scrubDrive(const TyreContact&);
  // slip as a share of the grip peak's (1 at the peak)
  static float normSlip(const TyreContact&);

 private:
  struct Res { float b0 = 0, a1 = 0, a2 = 0, y1 = 0, y2 = 0; };
  struct Wheel {
    Res tone[3];
    float hp1 = 0, hpx = 0;     // scrub high-pass state
    float lp = 0, lp2 = 0;      // off-track band state
    float sq = 0, sc = 0, off = 0;  // smoothed drives
    float wob = 0, wobT = 0;    // slow wander of the squeal
    float fBase;
  };
  float fs_;
  uint32_t rng_ = 0x1234567u;
  Wheel w_[4];
  float out_[4] = {};
  float noise();
  void tune(Res&, float hz, float q);
};

}  // namespace es
