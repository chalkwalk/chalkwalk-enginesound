#include "es/AirPath.h"
#include <algorithm>
#include <cmath>

namespace es {

namespace {
constexpr float kPi = float(M_PI), kC = 343.f, kHead = 0.0875f;
constexpr unsigned kLine = 1u << 16;  // samples of air: 468 m at 48 kHz
}  // namespace

AirPath::AirPath(float fs) : fs_(fs), fadeK_(1.f - std::exp(-1.f / (0.03f * fs))) {
  headK_ = std::tan(kC / kHead / fs);  // the head's corner, as Listener has it
  headA1_ = (headK_ - 1.f) / (headK_ + 1.f);
  line_.assign(kLine, 0.f);
  past_.assign(kPast, 1.5f);
}

float AirPath::was(float ago) const {
  ago = std::clamp(ago, 0.f, float(kPast - 2));
  const int i = int(ago);
  const float a = past_[size_t((pastAt_ - i) & (kPast - 1))], b = past_[size_t((pastAt_ - i - 1) & (kPast - 1))];
  return a + (b - a) * (ago - float(i));
}

void AirPath::clear() {
  std::fill(line_.begin(), line_.end(), 0.f);
  cur_ = old_ = Place{};
  fresh_ = true;
  sounding_ = false;
}

void AirPath::aim(const float to[3], int len, const float vel[3]) {
  // a cut to another camera: not a car crossing 40 m in a frame, but a new place to listen from
  if (std::hypot(to[0] - to_[0], to[1] - to_[1], to[2] - to_[2]) > 40.f) fresh_ = true;
  const float k = fresh_ ? 1.f : 1.f - std::exp(-float(len) / (0.03f * fs_));
  for (int j = 0; j < 3; ++j) { to_[j] = to[j]; mid_[j] += k * (to[j] - mid_[j]); at_[j] += k * (mid_[j] - at_[j]); }
  const float block = float(len) / fs_;
  if (fresh_) {
    // as if it had always been followed: behind by the smoothing's 60 ms, and further back along its way before that
    const float v[3] = {vel ? vel[0] : 0.f, vel ? vel[1] : 0.f, vel ? vel[2] : 0.f};
    for (int j = 0; j < 3; ++j) { mid_[j] -= 0.03f * v[j]; at_[j] -= 0.06f * v[j]; }
    for (int i = 0; i < kPast; ++i) {
      const float t = float(i) * block;
      past_[size_t((pastAt_ - i) & (kPast - 1))] = std::max(1.5f, std::hypot(at_[0] - t * v[0], at_[1] - t * v[1], at_[2] - t * v[2]));
    }
  } else {
    pastAt_ = (pastAt_ + 1) & (kPast - 1);
    past_[size_t(pastAt_)] = std::max(1.5f, std::hypot(at_[0], at_[1], at_[2]));
  }
  if (fresh_ && sounding_) { old_ = cur_; cur_ = Place{}; }
  // when it left: the time t ago whose distance takes t to cross (each step brings it nearer by v / c)
  float r = was(0.f);
  for (int i = 0; i < 6; ++i) r = was(r / kC / block);
  r_ = r;
  Place& p = cur_;
  p.gainTo = std::sqrt(0.5f) / r;
  for (int e = 0; e < 2; ++e) {
    const float th = std::acos(std::clamp((e == 0 ? at_[1] : -at_[1]) / was(0.f), -1.f, 1.f));
    const float round = th < 0.5f * kPi ? -std::cos(th) : th - 0.5f * kPi;
    p.delayTo[e] = std::clamp(double((r + kHead * round) / kC * fs_), 2., double(kLine - 2 * kStep));
    const float alpha = 1.05f + 0.95f * std::cos(th * 1.2f);
    p.b0[e] = (headK_ + alpha) / (headK_ + 1.f);
    p.b1[e] = (headK_ - alpha) / (headK_ + 1.f);
  }
  // the air: 29.7 dB a km at 4 kHz (ISO 9613-1, 20 C, 50% damp), as one pole with that loss there
  const float corner = 4000.f / std::sqrt(std::max(std::pow(10.f, 0.00297f * r) - 1.f, 0.02f));
  p.air = std::exp(-2.f * kPi * std::min(corner, 0.45f * fs_) / fs_);
  if (fresh_) {
    fresh_ = false;
    p.fade = 0.f;
    p.gain = p.gainTo;
    for (int e = 0; e < 2; ++e) p.delay[e] = p.delayTo[e];
  }
  sounding_ = true;
}

void AirPath::hear(Place& p, float at, float* out) {
  const float g = p.fade * (p.gain + (p.gainTo - p.gain) * at);
  for (int e = 0; e < 2; ++e) {
    const double d = p.delay[e] + (p.delayTo[e] - p.delay[e]) * double(at);
    const int di = int(d);
    const float f = float(d - di);
    const float a = line_[(w_ - unsigned(di)) & (kLine - 1)], b = line_[(w_ - unsigned(di) - 1) & (kLine - 1)];
    p.lp[e] = (1.f - p.air) * (g * (a + (b - a) * f)) + p.air * p.lp[e] + 1e-18f;
    p.y[e] = p.b0[e] * p.lp[e] + p.b1[e] * p.x[e] - headA1_ * p.y[e];
    p.x[e] = p.lp[e];
    out[e] += p.y[e];
  }
}

void AirPath::step(float in, bool on, float at, float& L, float& R) {
  line_[w_] = in;
  cur_.fade += fadeK_ * ((on ? 1.f : 0.f) - cur_.fade);
  float out[2] = {0.f, 0.f};
  hear(cur_, at, out);
  if (old_.fade > 1e-4f) { old_.fade -= fadeK_ * old_.fade; hear(old_, at, out); }
  L += out[0];
  R += out[1];
  w_ = (w_ + 1) & (kLine - 1);
}

void AirPath::done() {
  for (Place* p : {&cur_, &old_}) {
    p->gain = p->gainTo;
    for (int e = 0; e < 2; ++e) p->delay[e] = p->delayTo[e];
  }
}

}  // namespace es
