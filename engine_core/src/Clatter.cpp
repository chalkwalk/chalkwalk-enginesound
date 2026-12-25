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
float Clatter::kilos(const Landing& l) {
  // (a board: 3 mm of aluminium on a plastic core, some 4 kg/m2: a prior)
  return l.length * l.width * (l.board ? 4.f : (l.thick > 0.02f ? 200.f : 1000.f) * l.thick);
}

float Clatter::scrape(const Landing& l) {
  const float friction = 0.5f * kilos(l) * 9.81f * 10.f, v = std::max(l.speed, 0.f);  // W at 10 m/s
  return std::sqrt(1e-4f * friction * kRhoC / (2.f * kPi)) * std::pow(0.1f * v, 0.85f) * (l.soft ? 0.18f : 1.f);  // (soft ground: 15 dB under, a prior)
}

Clatter::Ring Clatter::ring(const Landing& l) {
  Ring r{};
  // the energy of what is heard: each tone's power at 1 m over the half space, for as long as it rings
  auto joules = [&] {
    float e = 0.f;
    for (int i = 0; i < kTones; ++i) if (r.pa[i] > 0.f) e += r.pa[i] * r.pa[i] / (2.f * kRhoC) * 2.f * kPi / (2.f * r.decay[i]);
    return e;
  };
  auto atMost = [&](float blow, bool exactly) {
    const float e = joules(), most = kHeard * blow;
    if (e > most || (exactly && e > 0.f)) for (float& p : r.pa) p *= std::sqrt(most / e);
  };
  if (l.board) {
    // a sheet so wide and thin has tones by the hundred: six of its bending modes, 0.45 h cL ((m / a)² + (n / b)²), spread over
    // what is heard; it comes down on its whole face, so its fall's energy, turning about an edge, is a third of m v² / 2
    static constexpr float kM[kTones] = {5, 7, 9, 12, 16, 23}, kN[kTones] = {3, 4, 6, 8, 11, 16};
    const float disc = std::sqrt(l.length * l.width / kPi), touch = l.soft ? 0.006f : 0.0015f;  // (the contact's length: priors)
    for (int i = 0; i < kTones; ++i) {
      const float f = 0.45f * l.thick * 4500.f * (kM[i] * kM[i] / (l.length * l.length) + kN[i] * kN[i] / (l.width * l.width));
      const float ka = 2.f * kPi * f / kC * disc, x = 0.03f * ka * ka * ka * ka, sigma = x / (1.f + x);
      r.hz[i] = f;
      r.pa[i] = f > 16000.f ? 0.f : std::sqrt(sigma) / (1.f + 4.f * f * f * touch * touch);
      r.decay[i] = kPi * f * 0.03f * (l.soft ? 5.f : 1.f) + kRhoC * sigma / 4.f;
    }
    atMost(kilos(l) * l.speed * l.speed / 6.f * (l.soft ? 0.1f : 1.f), true);  // (grass and gravel take nine tenths: a prior)
    return r;
  }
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
  atMost(0.5f * kilos(l) / 7.f * l.speed * l.speed, false);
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
  v->age = -std::max(int(ears(*v, l, d)), 0);
  v->left = -v->age + std::min(int(7.f / std::max(slow, 1.f) * fs_), int(2.f * fs_)) + 64;
}

template <class V> float Clatter::ears(V& v, const Landing& l, float d) const {
  const float far = d / kC * fs_;
  float least = 1e9f, delay[2];
  for (int e = 0; e < 2; ++e) {
    const float th = std::acos(std::clamp((e == 0 ? l.y : -l.y) / d, -1.f, 1.f));
    const float round = th < 0.5f * kPi ? -std::cos(th) : th - 0.5f * kPi;
    delay[e] = far + kHead * round / kC * fs_;
    least = std::min(least, delay[e]);
    const float alpha = 1.05f + 0.95f * std::cos(th * 1.2f);
    v.b0[e] = std::sqrt(0.5f) * (headK_ + alpha) / (headK_ + 1.f);
    v.b1[e] = std::sqrt(0.5f) * (headK_ - alpha) / (headK_ + 1.f);
  }
  for (int e = 0; e < 2; ++e) v.wait[e] = std::clamp(int(delay[e] - least), 0, 63);
  return least;
}

void Clatter::slide(const Landings& s, float* L, float* R, int n) {
  for (Drag& g : drag_) g.to = 0.f;
  for (int k = 0; k < std::min(s.sliding, Landings::kSliding); ++k) {
    const Landing& l = s.slide[k].plate;
    Drag* g = nullptr;
    for (Drag& q : drag_) if (q.id == s.slide[k].id) g = &q;
    if (!g) {
      for (Drag& q : drag_) if (q.id < 0) { g = &q; break; }
      if (!g) continue;  // (all still fading: its turn comes)
      *g = Drag{};
      g->id = s.slide[k].id;
      const Ring r = ring([&] { Landing at = l; at.speed = 3.f; return at; }());
      float all = 0.f;
      for (int i = 0; i < kTones; ++i) {
        if (r.pa[i] <= 0.f || r.hz[i] > 0.4f * fs_) continue;
        // (pressed on the road along its length: a loss of 0.25, a prior)
        const float w = 2.f * kPi * r.hz[i] / fs_, q = std::exp(-0.125f * w), q2 = q * q;
        g->a1[i] = 2.f * q * std::cos(w);
        g->a2[i] = q2;
        const float heard = r.pa[i] * r.pa[i] / r.decay[i];
        g->b[i] = heard * (1.f - q2) * (1.f - 2.f * q2 * std::cos(2.f * w) + q2 * q2) / (1.f + q2);
        all += heard;
      }
      for (float& b : g->b) b = all > 0.f ? std::sqrt(b / all) : 0.f;  // (a unit knock leaves unit energy among them)
    }
    const float d = std::max(std::sqrt(l.x * l.x + l.y * l.y + l.z * l.z), 1.f);
    ears(*g, l, d);
    g->to = scrape(l) / d;
    g->rate = std::clamp(l.speed * 500.f, 50.f, 0.5f * fs_);  // (a knock each 2 mm, as the crash's scrape)
  }
  const float k = 1.f - std::exp(-1.f / (0.02f * fs_));
  for (Drag& g : drag_) {
    if (g.id < 0) continue;
    const float each = std::sqrt(fs_ / std::max(g.rate, 1.f)), odds = g.rate / fs_;
    for (int i = 0; i < n; ++i, ++g.age) {
      g.level += k * (g.to - g.level);
      const float in = unit() < odds ? (unit() < 0.5f ? -1.f : 1.f) * each * g.level : 0.f;
      float sum = 0.f;
      for (int m = 0; m < kTones; ++m) {
        const float y = g.b[m] * in + g.a1[m] * g.y1[m] - g.a2[m] * g.y2[m];
        g.y2[m] = g.y1[m];
        g.y1[m] = std::fabs(y) < 1e-12f ? 0.f : y;
        sum += y;
      }
      g.past[g.age & 63] = sum;
      for (int e = 0; e < 2; ++e) {
        const float x = g.age >= g.wait[e] ? g.past[(g.age - g.wait[e]) & 63] : 0.f;
        g.y[e] = g.b0[e] * x + g.b1[e] * g.x[e] - headA1_ * g.y[e] + 1e-18f;
        g.x[e] = x;
        (e == 0 ? L : R)[i] += g.y[e];
      }
    }
    if (g.age > 1 << 24) g.age = 64 + (g.age & 63);  // (never past what an int holds)
    if (g.to == 0.f && g.level < 1e-5f) g.id = -1;
  }
}

void Clatter::process(const Landings& s, float* L, float* R, int n) {
  if (!started_ || s.count < seen_) { started_ = true; seen_ = s.count; }  // (or a new game, counting afresh)
  if (s.count != seen_) {
    const uint32_t fresh = std::min<uint32_t>(s.count - seen_, uint32_t(Landings::kKept));
    for (uint32_t k = fresh; k > 0; --k) start(s.recent[(s.count - k) % uint32_t(Landings::kKept)]);
    seen_ = s.count;
  }
  slide(s, L, R, n);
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
