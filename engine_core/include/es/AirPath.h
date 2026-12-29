#pragma once
#include <vector>

namespace es {

// A sound behind a length of air: it falls as 1/r, takes r/c to arrive (so its pitch rises coming and falls going), loses its highs
// to the air, and reaches two ears of a head facing forward. For another car, or for one's own heard from beside the road.
// RT once built.
class AirPath {
 public:
  static constexpr int kStep = 64;  // samples: aim at least this often
  explicit AirPath(float fs);
  void clear();  // no sound on its way yet, and what comes next is a new one
  // for the next `len` samples: where it is from the listener, m, ahead, left, up; and how fast it moves from there, m/s (used when
  // it is first heard from a place, for where it was while its sound was on the way, and between one telling and the next: a game says
  // where a car is once a picture, and held till the next its steps are a rattle)
  void aim(const float to[3], int len, const float vel[3] = nullptr);
  // one sample at 1 m in, two ears out (added); at: how far through `len`, 0..1; on: false, it dies away
  void step(float in, bool on, float at, float& L, float& R);
  void done();                          // after the last of `len`
  float fade() const { return cur_.fade; }
  float distance() const { return r_; }  // m, as heard now
  void silence() { cur_.fade = 0.f; old_.fade = 0.f; }

 private:
  // the two ears at one place
  struct Place {
    float fade = 0, air = 0, b0[2] = {1, 1}, b1[2] = {}, x[2] = {}, y[2] = {}, lp[2] = {};
    double delay[2] = {}, delayTo[2] = {};
    float gain = 0, gainTo = 0;
  };
  void hear(Place&, float at, float* out);
  float fs_, headA1_, headK_, fadeK_, r_ = 1.5f;
  std::vector<float> line_;
  float to_[3] = {}, mid_[3] = {}, at_[3] = {};  // smoothed twice (which way it is)
  float age_ = 0.f, far_ = 1.5f, away_ = 1.5f;   // s since it was last told; its distance, carried on at its own speed and drawn to what is told; that smoothed
  bool fresh_ = true, sounding_ = false;
  // its distance at each aim, so that what is heard now left it from where it was then: a moving source's shift is c / (c - v),
  // and its distance now would give (c + v) / c, 2 % flat at 50 m/s
  static constexpr int kPast = 2048;
  std::vector<float> past_;
  std::vector<unsigned> when_;  // samples: aims are not evenly apart
  int pastAt_ = 0;
  unsigned now_ = 0;
  float was(float samplesAgo) const;
  Place cur_, old_;  // old_: heard from where the last camera stood, dying away while the new one comes up
  unsigned w_ = 0;
};

}  // namespace es
