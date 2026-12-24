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
};

// The last few of them, and how many there have been.
struct Landings {
  static constexpr int kKept = 16;
  uint32_t count = 0;          // the newest is recent[(count - 1) % kKept]
  Landing recent[kKept];
};

// Pieces of cars landing (DESIGN §6.12): each a free thin plate, struck at a corner, ringing in its first bending and twisting
// tones. No level or tone is set by hand; what the material is made of, and the contact's length, are priors.
class Clatter {
 public:
  explicit Clatter(float fs);
  void process(const Landings&, float* L, float* R, int n);  // RT thread; adds

  static constexpr int kTones = 6;
  struct Ring { float hz[kTones], pa[kTones], decay[kTones]; };  // peak at 1 m; 1/s
  static Ring ring(const Landing&);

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
  uint32_t seen_ = 0;
  bool started_ = false;
  void start(const Landing&);
};

}  // namespace es
