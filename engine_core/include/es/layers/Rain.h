#pragma once
#include "es/Layer.h"
#include <cstdint>

namespace es {

// Rain on a car's roof and windscreen, and the wipers (DESIGN §6.13), from what an outside physics reports
// (EngineState::rain). Silent without rain or wipers.
//  - Drops arrive at random, 1 mm and larger, in the numbers and sizes of Marshall and Palmer's law (8000 e^(-4.1 R^-0.21 D)
//    a m³ a mm) at Gunn and Kinzer's falling speeds: 930 a m² a second at 6 mm/h.
//  - Each gives the panel all its momentum. Its force peaks at 0.9 rho v² D² (measured: 0.82 to 0.99, Sanjay et al.,
//    arXiv 2311.03012) and, to carry that momentum, dies away in 0.58 D/v.
//  - The panel (0.7 mm of steel with its damping pads; 5 mm of laminated glass) takes up power by a plate's mobility,
//    loses it by its loss factor, and radiates into a room of 1.6 m² of absorption. A laboratory's heavy rain (40 mm/h,
//    5 mm drops at 7 m/s) on the bare sheet comes to 56 to 60 dB(A) so. No level measured in a car could be read: the
//    losses, the lining over the roof and the absorption are priors.
//  - Driving, the windscreen meets more drops and harder: 42 dB(A) at rest, some 25 dB more at 30 m/s.
//  - Wipers: what of them is heard inside lies below 500 Hz, with peaks near 300 and 500 (a maker's article in VTE,
//    March 2022). How loud the sweep and the blade's flip at each end are: priors.
//  - The rain falling round the car, heard outside it: 32.6 + 12.8 lg R dB(A) on gravel, 45.4 + 8.4 lg R under trees, 48 + 10.2 lg R among
//    buildings (R mm/h; nights at three places in Japan over two months, Kobe University, da.lib.kobe-u.ac.jp 90009294, its figure 9), level
//    from 1 to 4 kHz in thirds of an octave, 4 dB down at 500 Hz and 10 at 8 kHz (its figure 11). Tarmac and grass are taken for gravel.
//    A tenth of it is single drops near by (a prior).
class Rain : public Layer {
 public:
  explicit Rain(float fs);
  const char* name() const override { return "rain"; }
  void pre(const EngineState& s, Network&) override { next(s.rain); }
  void next(const RainOnCar&);  // a sample on
  int pointCount() const override { return 1; }
  float pointOut(int) const override { return out_; }
  RadiatorTap pointTap(int) const override { return {0.2f, 0.f, 1.2f, false}; }
  float cabin() const { return cabin_; }  // Pa at the ears inside a closed car
  float atEar() const { return gate() * cabin_; }
  static float roundDb(const RainOnCar&);  // dB(A), outside
  float around(int ear) const { return gate() * round_[ear]; }  // Pa, from all sides

 private:
  static constexpr int kBands = 24, kSizes = 64, kKinds = 3;
  struct Panel {
    float a1[kBands], a2[kBands], b[kBands], y1[kBands] = {}, y2[kBands] = {};
    float push[kKinds] = {}, x1 = 0, x2 = 0;  // the force of small, middling and large drops
    float area = 1;
  };
  void build(Panel&, float area, float mass, float stiffness, float loss, float coincidence, float edge, bool lined);
  float strike(Panel&, float rate, float speed);  // Pa; rate: drops a second; speed: 0 their own, else m/s
  float unit();
  void hiss(const RainOnCar&);
  float fs_, out_ = 0, cabin_ = 0;
  Panel roof_, screen_;
  float size_[kSizes];   // m: drops' diameters, equally likely
  float perM2_ = 0;      // drops a second on a m² at 6 mm/h
  float left_ = 0;       // s of ringing still to come
  float wipe_ = 0, wiperLp_ = 0, wiperLp2_ = 0, flip_ = 1e9f, side_ = 0;
  uint32_t rng_ = 0x51f0a3cu;
  float round_[2] = {}, hs_[2][6] = {}, hissGain_ = 1, hissLp_ = 0, hissHp_ = 0, hissAt_ = 0, hissTo_ = 0;
  int hissIn_ = 0;
};

}  // namespace es
