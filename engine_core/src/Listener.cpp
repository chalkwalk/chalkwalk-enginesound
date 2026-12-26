#include "es/Listener.h"
#include <cmath>

namespace es {

namespace {
constexpr float kHead = 0.0875f;  // a head's radius, m
// A car's outside-to-inside level difference with the windows up: 15-20 dB to 1.6 kHz, 50 dB at 10 kHz
// (measured with the source inside; see DESIGN §7)
constexpr float kShellDb = -17.5f, kShellHz = 3200.f;
// The tyres come through the floor and arches instead: a panel keeps out 6 dB more an octave (the mass law), where
// that curve, of seals and vents, is flat. The corner is set so that ordinary closed cars come to about 70 dB(A)
// in all at 130 km/h, the middle of 32 measured (62-77; DESIGN §7)
constexpr float kFloorHz = 500.f;
// The cabin: 3.35 m3 (a saloon's), its sound gone (60 dB) in 0.07 s (a prior), so Sabine's absorption is
// 7.7 m2. A panel 0.7 m from the ear then sends 1/(2 pi r^2) straight to it for every 4/A off the surfaces
constexpr float kT60 = 0.07f, kDirect = 0.38f;
// path lengths across it, m: from seat-to-roof to its length and back (the mean, 4V/S, is about 1 m)
// The lengths and signs are the most even of a few thousand tried by calculation: no half octave from 63 Hz
// to 4 kHz, from the left, ahead or the right, is over 3.6 dB off its neighbours or leans that much more
constexpr float kAcross[8] = {0.92f, 1.10f, 1.12f, 1.82f, 1.87f, 2.49f, 3.16f, 4.80f};
constexpr float kIn[8] = {-1, -1, -1, -1, 1, -1, -1, -1}, kMid[8] = {1, -1, 1, -1, -1, 1, -1, -1}, kSide[8] = {1, 1, 1, 1, -1, -1, -1, 1};
}  // namespace

Listener::Listener(const Network& net, float fs, const std::vector<RadiatorTap>& extra) : fs_(fs) {
  for (int i = 0; i < net.radiatorCount(); ++i) taps_.push_back(net.tap(i));
  for (auto& t : extra) taps_.push_back(t);
  const unsigned n = 8192;  // > 0.1 s at 48 kHz
  mask_ = n - 1;
  lines_.assign(taps_.size(), std::vector<float>(n, 0.f));
  layout();
  const float w = std::tan(float(M_PI) * 20.f / fs_), q = std::sqrt(2.f);
  const float nn = 1.f / (1.f + q * w + w * w);
  hb0_ = nn; hb1_ = -2.f * nn; hb2_ = nn;
  ha1_ = 2.f * (w * w - 1.f) * nn; ha2_ = (1.f - q * w + w * w) * nn;

  // the body's low-pass: Butterworth, third order (a one-pole and a Q of 1)
  const float k = std::tan(float(M_PI) * kShellHz / fs_), d = 1.f / (1.f + k + k * k);
  s1b_ = k / (1.f + k); s1a_ = (k - 1.f) / (k + 1.f);
  s2b_ = k * k * d; s2a1_ = 2.f * (k * k - 1.f) * d; s2a2_ = (1.f - k + k * k) * d;
  // two ears 0.17 m apart hear a cabin's lows alike and its highs apart, from about c / 2d
  sideK_ = 1.f - std::exp(-2.f * float(M_PI) * 1000.f / fs_);
  for (int i = 0; i < kPaths; ++i) {
    room_[i].assign(kRoom, 0.f);
    roomLen_[i] = std::max(1, std::min(int(kAcross[i] / 343.f * fs_), int(kRoom) - 1));
    roomKeep_[i] = std::pow(10.f, -3.f * kAcross[i] / 343.f / kT60);
  }
  // the reflections' level: their energy, summed over the tail of one click, is what the direct part leaves
  double e = 0;
  for (int i = 0; i < int(0.3f * fs_); ++i) {
    float m, s;
    reflect(i == 0 ? 1.f : 0.f, m, s);
    e += 0.5 * (double(m) * m + double(s) * s);
  }
  shellGain_ = std::pow(10.f, kShellDb / 20.f);
  directGain_ = std::sqrt(kDirect);
  roomGain_ = std::sqrt((1.f - kDirect) / float(e));
  for (auto& r : room_) std::fill(r.begin(), r.end(), 0.f);
}

float Listener::highpass(int ch, float x) {
  const float y = hb0_ * x + hb1_ * hx_[ch][0] + hb2_ * hx_[ch][1] - ha1_ * hy_[ch][0] - ha2_ * hy_[ch][1];
  hx_[ch][1] = hx_[ch][0]; hx_[ch][0] = x;
  hy_[ch][1] = hy_[ch][0]; hy_[ch][0] = y;
  return y;
}

float Listener::through(Shell& s, float x) const {
  const float y = s1b_ * (x + s.x1) - s1a_ * s.y1;
  s.x1 = x; s.y1 = y;
  const float v = s2b_ * (y + 2.f * s.u1 + s.u2) - s2a1_ * s.v1 - s2a2_ * s.v2;
  s.u2 = s.u1; s.u1 = y;
  s.v2 = s.v1; s.v1 = v;
  return v;
}

void Listener::reflect(float in, float& mid, float& side) {
  float v[kPaths];
  for (int i = 0; i < kPaths; ++i) v[i] = roomKeep_[i] * room_[i][(rw_ - unsigned(roomLen_[i])) & (kRoom - 1)];
  mid = side = 0.f;
  for (int i = 0; i < kPaths; ++i) { mid += kMid[i] * v[i]; side += kSide[i] * v[i]; }
  // every path passes its sound on to all (a Householder reflection: none lost, none gained)
  float sum = 0;
  for (float x : v) sum += x;
  sum *= 2.f / kPaths;
  for (int i = 0; i < kPaths; ++i) room_[i][rw_ & (kRoom - 1)] = kIn[i] * in + v[i] - sum;
  ++rw_;
}

// L, R: at the ears with no body in the way; mono: the same without a head
void Listener::enter(float mono, float& L, float& R) {
  // (far below hearing: keeps a tail dying to silence off the processor's slow path for tiny numbers)
  mono += 1e-18f; L += 1e-18f; R += 1e-18f;
  float m, s;
  reflect(through(shell_[2], mono), m, s);
  midLp_ += sideK_ * (m - midLp_);
  sideLp_ += sideK_ * (s - sideLp_);
  const float half = std::sqrt(0.5f);
  m = half * m + (1.f - half) * midLp_;  // (all of the lows are common to both ears)
  s = half * (s - sideLp_);
  L = shellGain_ * (directGain_ * through(shell_[0], L) + roomGain_ * (m + s));
  R = shellGain_ * (directGain_ * through(shell_[1], R) + roomGain_ * (m - s));
}

void Listener::setPosition(ListenerPos p) { pos_ = p; layout(); }

void Listener::layout() {
  float lx, ly, lz;
  if (pos_ == ListenerPos::ExteriorRear) { lx = -5.f; ly = 0.f; lz = 1.2f; }
  else if (pos_ == ListenerPos::Cabin) { lx = ear_[0]; ly = ear_[1]; lz = ear_[2]; }
  else { lx = 1.5f; ly = 0.f; lz = 0.9f; }
  at_[0] = lx; at_[1] = ly; at_[2] = lz;
  paths_.clear();
  const float k = std::tan(343.f / kHead / fs_);  // the head's corner, 2c/a rad/s
  headA1_ = (k - 1.f) / (k + 1.f);
  for (auto& t : taps_) {
    const float dx = t.x - lx, dy = t.y - ly, dz = t.z - lz;
    const float r = std::max(0.3f, std::sqrt(dx * dx + dy * dy + dz * dz));
    Path path;
    path.g = std::sqrt(0.5f) / r;  // (a source ahead: half its power to each ear)
    for (int e = 0; e < 2; ++e) {
      // the angle between the source and the ear's own axis (left, then right)
      const float th = std::acos(std::max(-1.f, std::min(1.f, (e == 0 ? dy : -dy) / r)));
      const float round = th < 0.5f * float(M_PI) ? -std::cos(th) : th - 0.5f * float(M_PI);
      path.ear[e].delay = std::max(0, std::min(int((r + kHead * round) / 343.f * fs_), int(mask_)));
      // highs times alpha, 2 at the near ear to 0.1 at 150 degrees; lows times 1
      const float alpha = 1.05f + 0.95f * std::cos(th * 1.2f);
      path.ear[e].b0 = (k + alpha) / (k + 1.f);
      path.ear[e].b1 = (k - alpha) / (k + 1.f);
    }
    if (t.enclosed && pos_ == ListenerPos::ExteriorRear) {
      path.g *= std::pow(10.f, -10.f / 20.f);
      path.lpA = std::exp(-2.f * float(M_PI) * 1200.f / fs_);
    }
    if (t.under && closed_ && pos_ == ListenerPos::Cabin) path.lpA = std::exp(-2.f * float(M_PI) * kFloorHz / fs_);
    paths_.push_back(path);
  }
}

void Listener::process(const float* src, float& L, float& R, float addL, float addR) {
  float out[2] = {addL, addR}, mono = 0.5f * (addL + addR);
  for (size_t i = 0; i < paths_.size(); ++i) {
    lines_[i][w_] = src[i];
    Path& p = paths_[i];
    for (int e = 0; e < 2; ++e) {
      Ear& ear = p.ear[e];
      float v = p.g * lines_[i][(w_ - unsigned(ear.delay)) & mask_];
      if (p.lpA > 0.f) { p.lp[e] = (1.f - p.lpA) * v + p.lpA * p.lp[e]; v = p.lp[e]; }
      if (e == 0) mono += v;
      ear.y = ear.b0 * v + ear.b1 * ear.x - headA1_ * ear.y;
      ear.x = v;
      out[e] += ear.y;
    }
  }
  L = out[0];
  R = out[1];
  w_ = (w_ + 1) & mask_;
  if (closed_ && pos_ == ListenerPos::Cabin) enter(mono, L, R);
  L = highpass(0, L);
  R = highpass(1, R);
}

}  // namespace es
