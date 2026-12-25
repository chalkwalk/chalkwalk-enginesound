#pragma once
#include <cstdint>
#include <vector>

namespace es {

// A broken-off plate striking the ground, or a car striking it, as the listener has it: where (m ahead, left, up of them), its
// length, width and thickness (m), the speed of the corner that strikes (m/s).
struct Landing {
  float x = 0, y = 0, z = 0;
  float length = 0.1f, width = 0.05f, thick = 0.005f;
  float speed = 0;
  bool soft = false;  // on grass or gravel
  bool board = false; // a braking board's thin sheet, knocked off its post or coming down flat; speed: its fastest edge's
};

// The last few of them, and how many there have been.
struct Landings {
  static constexpr int kKept = 16;
  uint32_t count = 0;          // the newest is recent[(count - 1) % kKept]
  Landing recent[kKept];
  // the pieces sliding over the ground now, the loudest of them; id tells one from another while it slides
  static constexpr int kSliding = 6;
  int sliding = 0;
  struct Slide { Landing plate; int id = 0; } slide[kSliding];
};

// Pieces of cars landing (DESIGN §6.12): each a free thin plate, struck at a corner, ringing in its first bending and twisting
// tones. Of its blow's energy a hundredth at most is heard, which is what holds the big thin ones (a prior). No other level or tone is set by hand; what the material is made of, and the contact's length, are priors.
class Clatter {
 public:
  explicit Clatter(float fs);
  void process(const Landings&, float* L, float* R, int n);  // RT thread; adds

  static constexpr int kTones = 6;
  struct Ring { float hz[kTones], pa[kTones], decay[kTones]; };  // peak at 1 m; 1/s
  static Ring ring(const Landing&);
  static constexpr float kHeard = 0.01f;       // of a blow's energy, at most (a prior)
  static float kilos(const Landing&);
  // A piece dragged over the road, Pa rms at 1 m. How it grows with speed is measured, as v^0.7 to v^0.96 for dry rough surfaces
  // (Ben Abdelounis, as cited in arXiv 1310.5252); how loud it is, a ten-thousandth of friction's power at 10 m/s, a prior.
  static float scrape(const Landing&);

 private:
  static constexpr int kVoices = 24;
  struct Voice {
    float a1[kTones] = {}, a2[kTones] = {}, y1[kTones] = {}, y2[kTones] = {};
    float b0[2] = {1, 1}, b1[2] = {}, x[2] = {}, y[2] = {};
    int wait[2] = {};  // samples until it reaches each ear
    int left = 0;      // samples it still sounds, 0: free
    int age = 0;
    float past[64] = {};
  };
  float fs_, headA1_, headK_;
  Voice voice_[kVoices];
  // a sliding piece: its asperities' knocks, thousands a second, on the same plate's tones, dulled by lying on the road
  struct Drag {
    int id = -1;
    float a1[kTones] = {}, a2[kTones] = {}, b[kTones] = {}, y1[kTones] = {}, y2[kTones] = {};
    float level = 0, to = 0, rate = 0, b0[2] = {1, 1}, b1[2] = {}, x[2] = {}, y[2] = {}, past[64] = {};
    int wait[2] = {}, age = 0;
  };
  Drag drag_[Landings::kSliding];
  uint32_t rng_ = 0x2545f491u;
  float unit() { rng_ = rng_ * 1664525u + 1013904223u; return float(rng_ >> 8) * (1.f / 16777216.f); }
  void slide(const Landings&, float* L, float* R, int n);
  template <class V> float ears(V&, const Landing&, float d) const;  // both ears' filters and delays; the sooner's delay
  uint32_t seen_ = 0;
  bool started_ = false;
  void start(const Landing&);
};

}  // namespace es
