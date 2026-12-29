#include "es/Listener.h"
#include <algorithm>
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
// A side window's hole, m² and half its length and height, and where it is from the driver's ear (priors: a saloon's)
constexpr float kAbsorbs = 7.7f, kSideAt = 0.72f;
struct Hole { float x, y, area, along, up; };  // x: from the ear; y: from the middle of the car
constexpr Hole kHole[Listener::kPanes] = {{-1.7f, 0.f, 0.5f, 0.55f, 0.22f}, {0.25f, kSideAt, 0.4f, 0.42f, 0.22f}, {0.25f, -kSideAt, 0.4f, 0.42f, 0.22f},
                                          {-0.65f, kSideAt, 0.3f, 0.36f, 0.20f}, {-0.65f, -kSideAt, 0.3f, 0.36f, 0.20f}};
constexpr float kAcross[8] = {0.92f, 1.10f, 1.12f, 1.82f, 1.87f, 2.49f, 3.16f, 4.80f};
constexpr float kIn[8] = {-1, -1, -1, -1, 1, -1, -1, -1}, kMid[8] = {1, -1, 1, -1, -1, 1, -1, -1}, kSide[8] = {1, 1, 1, 1, -1, -1, -1, 1};
}  // namespace

Listener::Listener(const Network& net, float fs, const std::vector<RadiatorTap>& extra) : fs_(fs) {
  for (int i = 0; i < net.radiatorCount(); ++i) taps_.push_back(net.tap(i));
  for (auto& t : extra) taps_.push_back(t);
  const unsigned n = 8192;  // > 0.1 s at 48 kHz
  mask_ = n - 1;
  lines_.assign(taps_.size(), std::vector<float>(n, 0.f));
  for (auto* v : {&ear1_, &ear1To_, &room1_, &room1To_}) v->assign(taps_.size(), 0.f);
  openK_ = 1.f - std::exp(-1.f / (0.03f * fs_));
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
void Listener::enter(float mono, float& L, float& R, float straightL, float straightR, float in) {
  // (far below hearing: keeps a tail dying to silence off the processor's slow path for tiny numbers)
  mono += 1e-18f; L += 1e-18f; R += 1e-18f;
  float m, s;
  reflect(through(shell_[2], mono) + in, m, s);
  midLp_ += sideK_ * (m - midLp_);
  sideLp_ += sideK_ * (s - sideLp_);
  const float half = std::sqrt(0.5f);
  m = half * m + (1.f - half) * midLp_;  // (all of the lows are common to both ears)
  s = half * (s - sideLp_);
  L = shellGain_ * (directGain_ * through(shell_[0], L) + roomGain_ * (m + s)) + straightL;
  R = shellGain_ * (directGain_ * through(shell_[1], R) + roomGain_ * (m - s)) + straightR;
}

// What the broken windows let in. A room with a hole of S m² in it: the power falling on the hole comes in, and in a cabin that
// absorbs A m² stands at 4 S cos(angle) / A of the sound's strength outside (room acoustics' textbook balance); and an ear that sees
// the source through the hole hears it as if there were no car.
void Listener::windows() {
  const float room = 1.f / (std::pow(10.f, kShellDb / 20.f) * std::sqrt(1.f - kDirect));  // (reflect's input, for a level of 1 off the walls)
  for (float& v : sideTo_) v = 0.f;
  for (float& v : sideRoomTo_) v = 0.f;
  letsIn_ = 0.f;
  const bool in = closed_ && pos_ == ListenerPos::Cabin && open_ != 0;
  for (size_t i = 0; i < taps_.size(); ++i) {
    float straight = 0.f, power = 0.f;
    const RadiatorTap& t = taps_[i];
    const float d[3] = {t.x - at_[0], t.y - at_[1], t.z - at_[2]}, r2 = std::max(0.09f, d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    for (int p = 0; in && p < kPanes; ++p) {
      if (!((open_ >> p) & 1)) continue;
      const Hole& h = kHole[p];
      const bool back = p == 0;
      // across the hole's plane, along it, up it
      const float hx = at_[0] + h.x, hz = at_[2] - 0.05f;
      const float gap = back ? h.x : h.y - at_[1], reach = back ? d[0] : d[1], k = gap / (std::fabs(reach) > 1e-3f ? reach : 1e-3f);
      if (k > 0.f && k < 1.f && !t.under && !t.enclosed) {  // (beyond the plane: does the line to it go through the hole?)
        const float along = back ? at_[1] + k * d[1] : at_[0] + k * d[0] - hx, up = at_[2] + k * d[2] - hz;
        const float miss = std::hypot(std::max(std::fabs(along) - h.along, 0.f), std::max(std::fabs(up) - h.up, 0.f)) / 0.15f;  // (round its edge: a prior)
        straight = std::max(straight, 1.f / (1.f + miss * miss));
      }
      const float o[3] = {t.x - hx, t.y - h.y, t.z - hz}, q = std::sqrt(std::max(0.09f, o[0] * o[0] + o[1] * o[1] + o[2] * o[2]));
      const float out = back ? -o[0] : (h.y > 0.f ? o[1] : -o[1]);
      power += 4.f * h.area * std::max(out / q, 0.1f) / kAbsorbs * std::min(r2 / (q * q), 4.f);  // (0.1: bent round to it, a prior)
    }
    ear1To_[i] = straight;
    room1To_[i] = std::min(std::sqrt(power), 1.f) * room;
  }
  for (int p = 0; in && p < kPanes; ++p) {
    if (!((open_ >> p) & 1)) continue;
    const Hole& h = kHole[p];
    const float gap = p == 0 ? h.x : h.y - at_[1], far2 = h.x * h.x + (h.y - at_[1]) * (h.y - at_[1]);
    // of the half of the world on that side, how much the ear sees through it
    const float seen = std::min(h.area * std::fabs(gap) / std::sqrt(far2) / (2.f * float(M_PI) * far2), 0.6f), falls = 2.f * h.area / kAbsorbs;
    letsIn_ += 0.5f * (seen + falls);
    for (int e = 0; e < 2; ++e) {
      const float share = p == 0 ? 0.5f : (e == 0) == (h.y > 0.f) ? 1.f : 0.f;
      sideTo_[e] += share * seen;
      sideRoomTo_[e] += share * falls;
    }
  }
  for (int e = 0; e < 2; ++e) { sideTo_[e] = std::sqrt(std::min(sideTo_[e], 1.f)); sideRoomTo_[e] = std::min(std::sqrt(sideRoomTo_[e]), 1.f) * room; }
  letsIn_ = std::sqrt(std::min(letsIn_, 1.f));
  if (in) airy_ = true;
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
  windows();
}

void Listener::process(const float* src, float& L, float& R, float addL, float addR) {
  float out[2] = {addL, addR}, mono = 0.5f * (addL + addR);
  float straight[2] = {0.f, 0.f}, in = 0.f;
  if (airy_) {
    float most = 0.f;
    const float add[2] = {addL, addR};
    for (int e = 0; e < 2; ++e) {
      side_[e] += openK_ * (sideTo_[e] - side_[e]);
      sideRoom_[e] += openK_ * (sideRoomTo_[e] - sideRoom_[e]);
      straight[e] = side_[e] * add[e];
      in += sideRoom_[e] * add[e];
      most = std::max({most, side_[e], sideRoom_[e]});
    }
    if (open_ == 0 && most < 1e-4f) { airy_ = false; for (auto* v : {&ear1_, &room1_}) std::fill(v->begin(), v->end(), 0.f); }
  }
  for (size_t i = 0; i < paths_.size(); ++i) {
    lines_[i][w_] = src[i];
    Path& p = paths_[i];
    for (int e = 0; e < 2; ++e) {
      Ear& ear = p.ear[e];
      float v = p.g * lines_[i][(w_ - unsigned(ear.delay)) & mask_];
      if (airy_ && e == 0) {
        ear1_[i] += openK_ * (ear1To_[i] - ear1_[i]);
        room1_[i] += openK_ * (room1To_[i] - room1_[i]);
        in += room1_[i] * v;
      }
      if (p.lpA > 0.f) { p.lp[e] = (1.f - p.lpA) * v + p.lpA * p.lp[e]; v = p.lp[e]; }
      if (e == 0) mono += v;
      ear.y = ear.b0 * v + ear.b1 * ear.x - headA1_ * ear.y;
      ear.x = v;
      out[e] += ear.y;
      if (airy_) straight[e] += ear1_[i] * ear.y;
    }
  }
  L = out[0];
  R = out[1];
  w_ = (w_ + 1) & mask_;
  if (closed_ && pos_ == ListenerPos::Cabin) enter(mono, L, R, straight[0], straight[1], in);
  L = highpass(0, L);
  R = highpass(1, R);
}

}  // namespace es
