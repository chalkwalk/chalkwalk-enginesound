#pragma once
#include <vector>

namespace es {

// One echo of the car off a wall, as if from a second car behind it: where that one is, in the car's frame (m ahead, left, up, as the
// engine's own sources), how much the walls gave back (a pressure ratio), and the pitch below which a low wall lets it by.
struct Echo {
  int id = -1;  // tells one from another from call to call
  float x = 0, y = 0, z = 0.4f, much = 0, above = 0;
};
struct EchoSet {
  static constexpr int kMost = 8;
  int n = 0;
  Echo e[kMost];
};

// The echoes heard at a listener facing forward (DESIGN §7.5). A sample in, two ears out; nothing allocated once built.
class Echoes {
 public:
  explicit Echoes(float fs);
  void set(const EchoSet&, float lx, float ly, float lz);  // RT; once a block
  void step(float in, float& L, float& R);                 // adds
  void hush();                                             // RT: as if new
  bool any() const { return live_ > 0; }

 private:
  struct Ear { float delay = 0, mid = 0, to = 0, g = 0, gTo = 0, b0 = 1, b1 = 0, x = 0, y = 0, lo = 0; };
  struct Voice { int id = -1; bool wanted = false; float hpK = 0; Ear ear[2]; };
  float fs_, headA1_, headK_, follow_, drift_;
  std::vector<float> line_;
  unsigned w_ = 0, mask_;
  int live_ = 0;
  Voice voice_[EchoSet::kMost + 4];  // (four more, for those still dying away)
};

}  // namespace es
