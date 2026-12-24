#pragma once
#include "es/Layer.h"
#include <cstdint>

namespace es {

// The car's body struck, and dragged along a wall (DESIGN §6.11), from the blows an outside physics
// reports (EngineState::blow). Silent without one.
//  - The thud: the front gives way for T = 2 d / v at an even deceleration, d the crush a closing speed v leaves. Its force
//    comes up in 6 ms and shakes the whole body, whose tones below 500 Hz are broad (trim, glass and people take the rest).
//  - The bending: rails, panels and sides fold a length at a time, the load climbing and dropping with each fold, so
//    their force pulses at v / length, 300 Hz for a rail at 30 mph, and slides down as the car stops. Then what was left hanging gives way
//    part by part, slower and slower, each with its own thud and groan.
//  - The crumpling: thousands of small buckles a second wherever metal is folding, their energies by a power law,
//    p(E) ~ E^-1.45 (crumpled sheets: 1.3 to 1.6, Houle and Sethna 1996; Cirio et al. 2016 make crumpling's sound this way).
//  - How long it goes on is fitted to ten crash tests recorded at the laboratory (IIHS, 40 mph, DESIGN §6.11): 10 dB
//    down in 0.4 s, 18 in a second. Outside, 51 % of its energy lies below 500 Hz, 30 % from there to 2 kHz, 19 % above
//    (crash tests' recordings: Neale and Terpstra, Proc. Meet. Acoust. 1, 015001, 2007). Inside, the panels push on a
//    closed room: nine tenths lies below 500 Hz (one test recorded on board).
//  - Its peak in the cabin is 145 dB for "a typical crash" (Rouhana's figure), taken as 30 mph into a
//    wall (the speed: a prior), and grows with v: the energy with v², over a time that hardly changes.
//  - Priors: the fold lengths, the body's tones and their loss, how many parts settle, how the time grows with the
//    speed, a scrape 30 dB under a blow at the same speed.
//  - The airbag's bang, in the cabin only: some 60 litres of bag opening in 25 ms in a closed room of 3 m³ press its air
//    up by 1.4 p V / Vroom, 2.8 kPa or 163 dB (published peaks: 160 to 170), which leaks away; and the gas rushing out of its inflator,
//    a hiss (how loud and how long: priors). What lies below 40 Hz, which no loudspeaker here plays, is left out.
// Not in: glass. (The pieces' own fall: Clatter.h.)
class Crash : public Layer {
 public:
  explicit Crash(float fs);
  const char* name() const override { return "crash"; }
  void pre(const EngineState& s, Network&) override { next(s.blow); }
  void hush();  // what still rings is dropped
  void next(const Blow&);  // (a sample on: another car's has no engine model round it)
  int pointCount() const override { return 1; }
  float pointOut(int) const override { return out_; }
  RadiatorTap pointTap(int) const override { return {1.6f, 0.f, 0.6f, false}; }
  float cabin() const { return cabin_; }  // Pa at the ears inside
  float atEar() const { return gate() * cabin_; }  // through the body, Pa

  static constexpr float kPeakDb = 145.f, kAtSpeed = 13.4f;
  static float seconds(float closing);  // how long a blow lasts

 private:
  static constexpr int kModes = 19, kFolds = 3, kGives = 8;
  // one part of the car giving way: the whole front at the blow, single members as it settles
  struct Give {
    float at = -1, len = 0, amp = 0, speed = 0;  // s since it began (-1: none), how long it takes, its force, m/s at first
    float turn[kFolds] = {}, size[kFolds] = {}, high[kFolds] = {};  // of each kind of member: where in its fold, this fold's length and height
  };
  void begin(float speed, float len, float amp);
  float fs_, out_ = 0, cabin_ = 0;
  float a1_[kModes], a2_[kModes], b0_[kModes], push_[kModes], in_[kModes], y1_[kModes] = {}, y2_[kModes] = {};
  Give give_[kGives];
  uint32_t seen_ = 0;
  bool started_ = false;
  float left_ = 0, going_ = 0, amp_ = 0, speed_ = 0, fade_ = 0, last_ = 0;  // s of the crush left, how much still gives (1 at the blow), its size and speed, the fall a sample
  float f1_ = 0, f2_ = 0, x1_ = 0, x2_ = 0;  // the force and the clicks, a sample and two ago
  float scrape_ = 0, quiet_ = 1e9f;
  uint32_t rng_ = 0x3b9aca07u;
  float unit();  // 0..1
  float bag();   // the airbag's, Pa inside, a sample on
  float bagAt_ = -1.f, room_ = 0, hiss_ = 0, hiss2_ = 0, hp_[4] = {};  // s since it was fired (-1: silent), and what its sound remembers
  bool bagWas_ = false;
};

}  // namespace es
