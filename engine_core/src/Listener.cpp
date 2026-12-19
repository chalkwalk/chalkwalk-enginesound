#include "es/Listener.h"
#include <cmath>

namespace es {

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
  else { lx = 1.5f; ly = 0.f; lz = 0.9f; }
  paths_.clear();
  for (auto& t : taps_) {
    const float dx = t.x - lx, dy = t.y - ly, dz = t.z - lz;
    const float r = std::max(0.3f, std::sqrt(dx * dx + dy * dy + dz * dz));
    const float pan = std::max(-1.f, std::min(1.f, dy / r * 2.f));  // +1 = left
    const float th = (pan + 1.f) * 0.25f * float(M_PI);
    Path path{std::min(int(r / 343.f * fs_), int(mask_)), std::sin(th) / r, std::cos(th) / r};
    if (t.enclosed && pos_ != ListenerPos::EngineBay) {
      const float g = std::pow(10.f, -10.f / 20.f);
      path.gL *= g; path.gR *= g;
      path.lpA = std::exp(-2.f * float(M_PI) * 1200.f / fs_);
    }
    paths_.push_back(path);
  }
}

void Listener::process(const float* src, float& L, float& R) {
  L = R = 0.f;
  for (size_t i = 0; i < paths_.size(); ++i) {
    lines_[i][w_] = src[i];
    float v = lines_[i][(w_ - paths_[i].delay) & mask_];
    if (paths_[i].lpA > 0.f) { auto& p = paths_[i]; p.lp = (1.f - p.lpA) * v + p.lpA * p.lp; v = p.lp; }
    L += v * paths_[i].gL;
    R += v * paths_[i].gR;
  }
  w_ = (w_ + 1) & mask_;
  L = highpass(0, L);
  R = highpass(1, R);
}

}  // namespace es
