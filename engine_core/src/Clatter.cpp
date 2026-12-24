#include "es/Clatter.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kPi = 3.14159265f, kC = 343.f, kRhoC = 415.f, kHead = 0.0875f;
}

Clatter::Clatter(float fs) : fs_(fs) {
  headK_ = std::tan(kC / kHead / fs);  // the head's corner, as Listener has it
  headA1_ = (headK_ - 1.f) / (headK_ + 1.f);
}

// The tones of a free strip: bending along it 1.028 h cL / L² (22.37 / (2 pi sqrt 12)), its next 2.757 times that, the same across
// it, and twisting h cs / (L W) and twice that (textbook thin-plate results). A blow J on a corner, which gives way as m / 7 (a flat
// plate struck at a corner: 1 / (1 + 3 + 3)), sets a tone whose moving mass is m / 4 going at 4 J / m there, whatever the plate weighs. It
// radiates from both faces, into the half space over the ground, as well as a free disc of its area does: far less than
// a wall while it is small against the wave (0.03 (ka)^4, a disc's dipole).
Clatter::Ring Clatter::ring(const Landing& l) {
  Ring r{};
  // (a body's plastic: polypropylene or ABS, about 2 GPa and 1,000 kg/m3, loss 0.04; a wing: carbon skins on a light core, loss 0.02: priors)
  const bool wing = l.thick > 0.02f;
  const float cL = wing ? 2500.f : 1500.f, cs = 0.6f * cL, loss = wing ? 0.02f : 0.04f;
  const float a = std::max(l.length, 0.02f), b = std::max(l.width, 0.02f), h = std::max(l.thick, 0.0005f);
  const float along = 1.028f * h * cL / (a * a), across = 1.028f * h * cL / (b * b), twist = h * cs / (a * b);
  const float hz[kTones] = {along, 2.757f * along, across, 2.757f * across, twist, 2.f * twist};
  const float rebound = 1.3f, corner = 4.f * rebound * l.speed / 7.f;  // m/s
  const float touch = l.soft ? 0.004f : 0.0004f;                       // s, the contact (priors)
  const float disc = std::sqrt(a * b / kPi);
  // the tones share no more than the bounce loses, (1 - 0.3²) of half (m / 7) v²; each holds (m / 8) of its corner speed squared
  auto pulse = [&](float f) { return f < 30.f || f > 16000.f ? 0.f : 1.f / (1.f + 4.f * f * f * touch * touch); };  // a half-sine push's spectrum, its outline
  float held = 0.f;
  for (float f : hz) held += pulse(f) * pulse(f) * corner * corner / 8.f;
  const float share = std::min(1.f, std::sqrt(0.91f / 14.f * l.speed * l.speed / std::max(held, 1e-9f)));
  for (int i = 0; i < kTones; ++i) {
    r.hz[i] = hz[i];
    const float ka = 2.f * kPi * hz[i] / kC * disc, x = 0.03f * ka * ka * ka * ka, sigma = x / (1.f + x);
    // the mean of the squared speed over the plate: a quarter of the corner's, and half for a sine; W = rho c S sigma of it
    r.pa[i] = std::sqrt(2.f) * kRhoC * corner * share * pulse(hz[i]) * std::sqrt(2.f * a * b * sigma / (16.f * kPi));
    // it dies by the material's loss and by what it gives away; on soft ground, lying in it, ten times as fast (a prior)
    // (what it gives away: rho c sigma from each face, against its weight per m2, about 1,000 h in plastic and 200 h in a sandwich)
    r.decay[i] = kPi * hz[i] * loss * (l.soft ? 10.f : 1.f) + kRhoC * sigma / ((wing ? 200.f : 1000.f) * h);
  }
  return r;
}

void Clatter::start(const Landing& l) {
  const Ring r = ring(l);
  const float d = std::max(std::sqrt(l.x * l.x + l.y * l.y + l.z * l.z), 1.f);
  float most = 0.f, slow = 1e9f;
  for (int i = 0; i < kTones; ++i) if (r.pa[i] > 0.f) { most += r.pa[i]; slow = std::min(slow, r.decay[i]); }
  if (most / d < 2e-3f) return;  // (40 dB: not heard beside an engine)
  Voice* v = &voice_[0];
  for (Voice& q : voice_) { if (q.left <= 0) { v = &q; break; } if (q.left < v->left) v = &q; }
  *v = Voice{};
  for (int i = 0; i < kTones; ++i) {
    if (r.pa[i] <= 0.f || r.hz[i] > 0.45f * fs_) continue;
    const float w = 2.f * kPi * r.hz[i] / fs_, g = std::exp(-r.decay[i] / fs_);
    v->a1[i] = 2.f * g * std::cos(w);
    v->a2[i] = g * g;
    // (the recursion's state for g^n sin(w n) from n = 0)
    v->y1[i] = 0.f;
    v->y2[i] = -r.pa[i] / d * std::sin(w) / g;
  }
  // (sin(-w) / g is the sample before: the next one out is 0, then it rises)
  const float far = d / kC * fs_;
  float least = 1e9f, delay[2];
  for (int e = 0; e < 2; ++e) {
    const float th = std::acos(std::clamp((e == 0 ? l.y : -l.y) / d, -1.f, 1.f));
    const float round = th < 0.5f * kPi ? -std::cos(th) : th - 0.5f * kPi;
    delay[e] = far + kHead * round / kC * fs_;
    least = std::min(least, delay[e]);
    const float alpha = 1.05f + 0.95f * std::cos(th * 1.2f);
    v->b0[e] = std::sqrt(0.5f) * (headK_ + alpha) / (headK_ + 1.f);
    v->b1[e] = std::sqrt(0.5f) * (headK_ - alpha) / (headK_ + 1.f);
  }
  v->age = -std::max(int(least), 0);
  for (int e = 0; e < 2; ++e) v->wait[e] = std::clamp(int(delay[e] - least), 0, 63);
  v->left = -v->age + std::min(int(7.f / std::max(slow, 1.f) * fs_), int(2.f * fs_)) + 64;
}

void Clatter::process(const Landings& s, float* L, float* R, int n) {
  if (!started_ || s.count < seen_) { started_ = true; seen_ = s.count; }  // (or a new game, counting afresh)
  if (s.count != seen_) {
    const uint32_t fresh = std::min<uint32_t>(s.count - seen_, uint32_t(Landings::kKept));
    for (uint32_t k = fresh; k > 0; --k) start(s.recent[(s.count - k) % uint32_t(Landings::kKept)]);
    seen_ = s.count;
  }
  for (Voice& v : voice_) {
    if (v.left <= 0) continue;
    for (int i = 0; i < n && v.left > 0; ++i, --v.left, ++v.age) {
      if (v.age < 0) continue;
      float sum = 0.f;
      for (int m = 0; m < kTones; ++m) {
        const float y = v.a1[m] * v.y1[m] - v.a2[m] * v.y2[m];
        v.y2[m] = v.y1[m];
        v.y1[m] = std::fabs(y) < 1e-12f ? 0.f : y;
        sum += y;
      }
      v.past[v.age & 63] = sum;
      for (int e = 0; e < 2; ++e) {
        const float in = v.age >= v.wait[e] ? v.past[(v.age - v.wait[e]) & 63] : 0.f;
        v.y[e] = v.b0[e] * in + v.b1[e] * v.x[e] - headA1_ * v.y[e] + 1e-18f;
        v.x[e] = in;
        (e == 0 ? L : R)[i] += v.y[e];
      }
    }
  }
}

}  // namespace es
