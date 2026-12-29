#include "es/Echoes.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kPi = 3.14159265f, kC = 343.f, kHead = 0.0875f;  // (the head as Listener has it)
}

Echoes::Echoes(float fs) : fs_(fs), line_(size_t(1) << 15, 0.f), mask_((1u << 15) - 1) {
  headK_ = std::tan(kC / kHead / fs);
  headA1_ = (headK_ - 1.f) / (headK_ + 1.f);
  follow_ = 1.f - std::exp(-1.f / (0.03f * fs));
  drift_ = 1.f - std::exp(-1.f / (0.08f * fs));  // (0.03 s let a picture's steps through as a flutter of 0.2 %; an echo a sixth of a second late in its pitch is not noticed)
}

void Echoes::hush() {
  std::fill(line_.begin(), line_.end(), 0.f);
  for (Voice& v : voice_) v = Voice{};
  live_ = 0;
}

void Echoes::set(const EchoSet& s, float lx, float ly, float lz) {
  for (Voice& v : voice_) v.wanted = false;
  for (int i = 0; i < std::min(s.n, EchoSet::kMost); ++i) {
    const Echo& e = s.e[i];
    Voice* v = nullptr;
    for (Voice& q : voice_) if (q.id == e.id) v = &q;
    const bool fresh = !v;
    if (!v) for (Voice& q : voice_) if (q.id < 0) { v = &q; break; }
    if (!v) continue;  // (its turn comes when another has died away)
    if (fresh) { *v = Voice{}; v->id = e.id; }
    v->wanted = true;
    v->hpK = 1.f - std::exp(-2.f * kPi * e.above / fs_);
    const float dx = e.x - lx, dy = e.y - ly, dz = e.z - lz, d = std::max(std::sqrt(dx * dx + dy * dy + dz * dz), 1.f);
    for (int k = 0; k < 2; ++k) {
      const float th = std::acos(std::clamp((k == 0 ? dy : -dy) / d, -1.f, 1.f));
      const float round = th < 0.5f * kPi ? -std::cos(th) : th - 0.5f * kPi, alpha = 1.05f + 0.95f * std::cos(th * 1.2f);
      Ear& a = v->ear[k];
      a.to = std::clamp((d + kHead * round) / kC * fs_, 1.f, float(mask_ - 2));
      // (a new one; or heard from another place altogether, 45 m or more away: a cut, not a drive)
      if (fresh || std::fabs(a.to - a.delay) > 45.f / kC * fs_) { a.delay = a.mid = a.to; a.g = 0.f; }
      a.gTo = std::sqrt(0.5f) * e.much / d;
      a.b0 = (headK_ + alpha) / (headK_ + 1.f);
      a.b1 = (headK_ - alpha) / (headK_ + 1.f);
    }
  }
  live_ = 0;
  for (Voice& v : voice_) {
    if (v.id < 0) continue;
    if (!v.wanted) {
      v.ear[0].gTo = v.ear[1].gTo = 0.f;
      if (v.ear[0].g < 1e-5f && v.ear[1].g < 1e-5f) { v.id = -1; continue; }
    }
    ++live_;
  }
}

void Echoes::step(float in, float& L, float& R) {
  line_[w_ & mask_] = in;
  if (live_ > 0)
    for (Voice& v : voice_) {
      if (v.id < 0) continue;
      for (int k = 0; k < 2; ++k) {
        Ear& a = v.ear[k];
        a.mid += drift_ * (a.to - a.mid);  // (twice smoothed, so that the steps from frame to frame are not heard)
        a.delay += drift_ * (a.mid - a.delay);  // (as the wall comes nearer the echo's pitch rises, as it should)
        a.g += follow_ * (a.gTo - a.g);
        const unsigned whole = unsigned(a.delay);
        const float f = a.delay - float(whole);
        float x = a.g * (line_[(w_ - whole) & mask_] * (1.f - f) + line_[(w_ - whole - 1) & mask_] * f);
        a.lo += v.hpK * (x - a.lo);
        x -= a.lo;  // (what goes over and round a low wall)
        const float y = a.b0 * x + a.b1 * a.x - headA1_ * a.y + 1e-18f;
        a.x = x;
        a.y = y;
        (k == 0 ? L : R) += y;
      }
    }
  ++w_;
}

}  // namespace es
