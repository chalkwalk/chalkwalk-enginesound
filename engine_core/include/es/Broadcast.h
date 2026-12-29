#pragma once
#include <algorithm>
#include <cmath>

namespace es {

// What a broadcast does to a trackside microphone: each is set for how far it stands from the road, so that a car going by is as
// loud from any of them; then a compressor holds the mix near one loudness, a car far off brought up and one close by brought down.
// (The limiter is Synth's own, after this.) All its figures are priors.
class Broadcast {
 public:
  static constexpr float kHeldTo = 0.5f;   // Pa rms: about -16 dBFS at the usual volume
  static constexpr float kRatio = 3.f;     // dB in for a dB out
  static constexpr float kUp = 16.f, kDown = 0.25f;  // 24 dB up at most, 12 down
  static constexpr float kRef = 5.f;       // m: a car heard from here is left as it is (the chase view's ear)
  explicit Broadcast(float fs) : attack_(1.f - std::exp(-1.f / (0.08f * fs))), release_(1.f - std::exp(-1.f / (1.2f * fs))), ease_(1.f - std::exp(-1.f / (0.02f * fs))) {}
  void clear() { fresh_ = true; }
  void setNear(float m) { set_ = std::clamp(m, 2.f, 60.f) / kRef; }
  void step(float& L, float& R) {
    if (fresh_) { mic_ = set_; ms_ = 1e-3f; }  // (starts turned well up, and is down in a moment)
    mic_ += ease_ * (set_ - mic_);
    L *= mic_;
    R *= mic_;
    const float p = 0.5f * (L * L + R * R);
    ms_ += (p > ms_ ? attack_ : release_) * (p - ms_);
    if (--left_ <= 0 || fresh_) {
      left_ = 32;
      to_ = std::clamp(std::pow(kHeldTo / std::sqrt(std::max(ms_, 1e-9f)), 1.f - 1.f / kRatio), kDown, kUp);
    }
    if (fresh_) { gain_ = 1.f; fresh_ = false; }
    gain_ += ease_ * (to_ - gain_);
    L *= gain_;
    R *= gain_;
  }

 private:
  float attack_, release_, ease_, set_ = 1.f, mic_ = 1.f, ms_ = 0.f, to_ = 1.f, gain_ = 1.f;
  int left_ = 0;
  bool fresh_ = true;
};

}  // namespace es
