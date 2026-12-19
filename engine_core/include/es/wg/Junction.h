#pragma once

namespace es::wg {

// N-port parallel (pressure-continuity) junction of pressure waves.
//   p_J  = (2·Σ Y_i·in_i + Usrc) / (Σ Y_i + Yext)
//   out_i = p_J − in_i
// Usrc is volume velocity forced into the node; a Norton source of pressure P
// behind conductance G enters as Usrc += G·P, Yext += G. Returns p_J.
float scatter(const float* Y, const float* in, float* out, int n, float Usrc, float Yext);

// Open pipe end: inverting, low-pass reflection (|R| ≤ 1, cutoff c/(2π·radius)).
// radiated() is the far-field pressure at 1 m: ρ/(4π)·dU/dt of the mouth flow.
class OpenEnd {
 public:
  OpenEnd(float radius, float fs, float c);
  void setSoundSpeed(float c);
  // returns the reflected wave; k ≤ 1 scales the reflection (exit loss)
  float process(float pIn, float Y, float k = 1.f);
  float radiated() const { return rad_; }
  float mouthFlow() const { return U_; }

 private:
  float radius_, fs_, a_ = 0.f, lp_ = 0.f, U_ = 0.f, rad_ = 0.f;
};

}  // namespace es::wg
