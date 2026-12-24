#pragma once
#include "es/Layer.h"
#include <cstdint>

namespace es {

// The car's body struck, and dragged along a wall (DESIGN §6.11), from the blows an outside physics
// reports (EngineState::blow). Silent without one.
//  - The metal folds for T = 2 d / v at an even deceleration, d the crush a closing speed v leaves, in thousands of small
//    buckles a second whose energies follow a power law, p(E) ~ E^-1.45 (crumpled sheets: 1.3 to 1.6, Houle and Sethna
//    1996; Cirio et al. 2016 make crumpling's sound this way), each ringing the body's panels. Then they thin out: a roar
//    that breaks up into single clanks. How many, and how fast they thin out, are fitted to one recorded crash (Sim et al.
//    2019, DESIGN §6.11): within 3 dB of its loudest for 0.9 s, still bursting after 2; the time grows with the speed (a prior).
//  - Its energy lies 51 % below 500 Hz, 30 % from there to 2 kHz, 19 % above (crash tests' recordings:
//    Neale and Terpstra, Proc. Meet. Acoust. 1, 015001, 2007).
//  - Its peak in the cabin is 145 dB for "a typical crash" (Rouhana's figure), taken as 30 mph into a
//    wall (the speed: a prior), and grows with v: the energy with v², over a time that hardly changes.
//  - Priors: the panels' tones and how fast they die (their loss with trim on), as loud at
//    1 m outside as in the cabin, a scrape 30 dB under a blow at the same speed.
// Not in: glass. (The pieces' own fall: Clatter.h.)
class Crash : public Layer {
 public:
  explicit Crash(float fs);
  const char* name() const override { return "crash"; }
  void pre(const EngineState& s, Network&) override { next(s.blow); }
  void hush() { left_ = rate_ = amp_ = scrape_ = 0.f; quiet_ = 1e9f; for (int m = 0; m < kModes; ++m) y1_[m] = y2_[m] = 0.f; }  // what still rings is dropped
  void next(const Blow&);  // (a sample on: another car's has no engine model round it)
  int pointCount() const override { return 1; }
  float pointOut(int) const override { return out_; }
  RadiatorTap pointTap(int) const override { return {1.6f, 0.f, 0.6f, false}; }
  float atEar() const { return gate() * out_; }  // through the body, Pa

  static constexpr float kPeakDb = 145.f, kAtSpeed = 13.4f;
  static float seconds(float closing);  // how long a blow lasts

 private:
  static constexpr int kModes = 12;  // four a band
  float fs_, out_ = 0;
  float a1_[kModes], a2_[kModes], b0_[kModes], y1_[kModes] = {}, y2_[kModes] = {};
  uint32_t seen_ = 0;
  bool started_ = false;
  float left_ = 0, rate_ = 0, amp_ = 0, fade_ = 0;  // s of the folding left, clicks a second, their size, the rate's fall a sample
  float scrape_ = 0, quiet_ = 1e9f;
  uint32_t rng_ = 0x3b9aca07u;
  float unit();  // 0..1
};

}  // namespace es
