#include "es/Listener.h"
#include <cmath>

namespace es {

namespace { constexpr float kHead = 0.0875f; }  // a head's radius, m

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
}

float Listener::highpass(int ch, float x) {
  const float y = hb0_ * x + hb1_ * hx_[ch][0] + hb2_ * hx_[ch][1] - ha1_ * hy_[ch][0] - ha2_ * hy_[ch][1];
  hx_[ch][1] = hx_[ch][0]; hx_[ch][0] = x;
  hy_[ch][1] = hy_[ch][0]; hy_[ch][0] = y;
  return y;
}

void Listener::setPosition(ListenerPos p) { pos_ = p; layout(); }

void Listener::layout() {
  float lx, ly, lz;
  if (pos_ == ListenerPos::ExteriorRear) { lx = -5.f; ly = 0.f; lz = 1.2f; }
  else if (pos_ == ListenerPos::Cabin) { lx = ear_[0]; ly = ear_[1]; lz = ear_[2]; }
  else { lx = 1.5f; ly = 0.f; lz = 0.9f; }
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
    paths_.push_back(path);
  }
}

void Listener::process(const float* src, float& L, float& R) {
  float out[2] = {0.f, 0.f};
  for (size_t i = 0; i < paths_.size(); ++i) {
    lines_[i][w_] = src[i];
    Path& p = paths_[i];
    for (int e = 0; e < 2; ++e) {
      Ear& ear = p.ear[e];
      float v = p.g * lines_[i][(w_ - unsigned(ear.delay)) & mask_];
      if (p.lpA > 0.f) { p.lp[e] = (1.f - p.lpA) * v + p.lpA * p.lp[e]; v = p.lp[e]; }
      ear.y = ear.b0 * v + ear.b1 * ear.x - headA1_ * ear.y;
      ear.x = v;
      out[e] += ear.y;
    }
  }
  L = out[0];
  R = out[1];
  w_ = (w_ + 1) & mask_;
  L = highpass(0, L);
  R = highpass(1, R);
}

}  // namespace es
