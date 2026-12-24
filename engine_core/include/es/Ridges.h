#pragma once
#include <cmath>

namespace es {

// The tones of a tyre running over a kerb's evenly spaced ridges: the rate it meets them at, and its
// overtones (the second, third and fourth), from one sine a wheel.
// Levels: a sine of 7.9 mm from trough to crest every 0.36 m, driven over by three saloons (Caltrans, "Design and
// Acoustic Evaluation of Optimal Sinusoidal Mumble Strips", 2018, Figs. 23-25, 35-37, 50; read off the plots,
// the A-weighting taken off). Other heights in proportion.
struct Ridges {
  static constexpr float kMeasuredHeight = 0.0079f;
  float turn = 0;  // of a ridge, 0..1
  // where each wheel (FL, FR, RL, RR) starts: a car's front and rear wheels on one kerb a quarter of a ridge out of step, so
  // that their powers add (the true wheelbase over the ridges' spacing is anything; 2.6 m over 0.45 is near this)
  static float start(int wheel) { return 0.5f * float(wheel % 2) + 0.25f * float(wheel / 2); }

  void roll(float speedMs, float pitch, float fs) {
    turn += speedMs / (pitch * fs);
    turn -= std::floor(turn);
  }
  // unit rms in the first, the others by their strengths against it
  float tone(float second, float third, float fourth) const {
    const float a = 6.2831853f * turn, s = std::sin(a), c = std::cos(a), s2 = 2 * s * c, c2 = 1 - 2 * s * s;
    return 1.41421356f * (s + second * s2 + third * (s * c2 + c * s2) + fourth * 2 * s2 * c2);
  }
};

}  // namespace es
