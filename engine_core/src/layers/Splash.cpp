#include "es/layers/Splash.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kPi = 3.14159265f;
// The largest bubbles, 15 mm in water (217 Hz). Mud holds only great slow ones, 12 to 40 mm, and damps them (all priors)
constexpr float kLeast = 0.4e-3f, kMost = 15e-3f, kMudLeast = 12e-3f, kMudMost = 40e-3f, kMudDamping = 5.f;
constexpr float kMudShare = 1.f / 3.f;
constexpr float kDeaf = 2.f;  // W: under this nothing is heard
float amp(float r) { return r / 10e-3f; }  // a larger bubble rings louder, in proportion (prior)
}  // namespace

// radiation and heat loss, then viscosity (van den Doel, ACM Trans. Applied Perception 2(4), 2005: from memory)
float Splash::decay(float r) { return 0.13f / r + 0.0072f * std::pow(r, -1.5f); }

Splash::Splash(float fs) : fs_(fs) {
  for (int mud = 0; mud < 2; ++mud) {
    const float lo = mud ? kMudLeast : kLeast, hi = mud ? kMudMost : kMost;
    constexpr int n = 4000;
    double all = 0;
    auto radius = [&](int k) { return lo * std::pow(hi / lo, (float(k) + 0.5f) / float(n)); };
    auto count = [&](float r) { const float x = r / 1e-3f; return double(r) * std::pow(double(x), x > 1.f ? -10.0 / 3.0 : -1.5); };  // (per ln r)
    for (int k = 0; k < n; ++k) all += count(radius(k));
    double sum = 0;
    int at = 0;
    for (int k = 0; k < n; ++k) {
      sum += count(radius(k)) / all;
      while (at < kSizes && (float(at) + 0.5f) / float(kSizes) <= sum) size_[mud][at++] = radius(k);
    }
    while (at < kSizes) size_[mud][at++] = hi;
    double e = 0;
    for (float r : size_[mud]) e += amp(r) * amp(r) / (4.f * decay(r) * (mud ? kMudDamping : 1.f)) / float(kSizes);
    energy_[mud] = float(e);
  }
}

void Splash::pre(const EngineState& s, Network&) {
  const float a = 1.f / (0.03f * fs_);
  for (int i = 0; i < 4; ++i) {
    Wheel& w = w_[i];
    const TyreContact& t = s.tyres[i];
    w.power += a * (std::max(t.stirW, 0.f) - w.power);
    out_[i] = 0.f;
    if (w.power < kDeaf && w.live == 0) continue;
    const int mud = t.thick > 0.5f ? 1 : 0;
    // bubbles born a second: more with more power, as many as can be kept; the rest of the power makes them louder (priors)
    const float rate = mud ? std::min(4.f + 0.01f * w.power, 40.f) : std::min(100.f + 0.4f * w.power, 1500.f);
    if (w.power >= kDeaf && uniform() < rate / fs_) {
      const float r = size_[mud][std::min(int(uniform() * float(kSizes)), kSizes - 1)], d = decay(r) * (mud ? kMudDamping : 1.f);
      // pressure at 1 m over a hard plane: p² = rho c W / 2 pi
      const float rms2 = 415.f * kEfficiency * (mud ? kMudShare : 1.f) * w.power / (2.f * kPi);
      Bubble& b = w.b[w.next];
      if (b.left <= 0) {  // (all ringing: this one is lost)
        const float th = 2.f * kPi * std::min(hz(r), 0.45f * fs_) / fs_, q = std::exp(-d / fs_);
        b.a1 = 2.f * q * std::cos(th); b.a2 = -q * q;
        b.y1 = 0.f; b.y2 = -amp(r) * std::sqrt(rms2 / (rate * energy_[mud])) * std::sin(th) / (q * q) * (uniform() < 0.5f ? -1.f : 1.f);
        b.left = int(6.9f / d * fs_);  // (to -60 dB)
        ++w.live;
      }
      w.next = (w.next + 1) % kVoices;
    }
    float y = 0.f;
    if (w.live > 0)
      for (Bubble& b : w.b) {
        if (b.left <= 0) continue;
        const float v = b.a1 * b.y1 + b.a2 * b.y2;
        b.y2 = b.y1; b.y1 = v;
        y += v;
        if (--b.left <= 0) --w.live;
      }
    out_[i] = gate() * y;
  }
}

}  // namespace es
