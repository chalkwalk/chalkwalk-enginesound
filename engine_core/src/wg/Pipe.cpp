#include "es/wg/Pipe.h"
#include <algorithm>
#include <cmath>

namespace es::wg {

float soundSpeed(float T) { return 20.05f * std::sqrt(T); }
float gasDensity(float T) { return 353.f / T; }
float admittance(float area, float T) { return area / (gasDensity(T) * soundSpeed(T)); }

Pipe::Pipe(float length, float diameter, float fs, int maxDelay, float lossMul)
    : length_(length), area_(float(M_PI) * 0.25f * diameter * diameter),
      radius_(0.5f * diameter), fs_(fs), lossMul_(lossMul) {
  unsigned n = 8;
  while (n < unsigned(maxDelay + 8)) n <<= 1;
  bufR_.assign(n, 0.f);
  bufL_.assign(n, 0.f);
  mask_ = n - 1;
  setTemperature(293.f, true);
}

void Pipe::computeLoss(float T) {
  if (lossMul_ <= 0.f) { g_ = 1.f; a_ = 0.f; return; }
  // Kirchhoff wall loss α(f) = K·√f / r  (Np/m); μ ≈ 1.8e-5·(T/293)^0.7 Pa·s
  const float mu = 1.8e-5f * std::pow(T / 293.f, 0.7f);
  const float K = 1.5f * std::sqrt(float(M_PI) * mu / gasDensity(T)) / soundSpeed(T);
  auto atten = [&](float f) { return std::exp(-lossMul_ * K * std::sqrt(f) / radius_ * length_); };
  g_ = atten(200.f);
  const float t = std::min(atten(4000.f) / g_, 0.9999f);
  const float w = 2.f * float(M_PI) * 4000.f / fs_;
  const float c = 1.f - t * t * std::cos(w), d = 1.f - t * t;
  a_ = (c - std::sqrt(std::max(c * c - d * d, 0.f))) / d;
}

void Pipe::setAbsorption(float hfDb, float cornerHz) {
  abs_ = hfDb > 0.f && cornerHz > 0.f;
  if (!abs_) { sDelay_ = 0.f; return; }
  // H(s) = (g·s + ωc)/(s + ωc): DC 1, HF g. Bilinear with prewarp.
  const float g = std::pow(10.f, -hfDb / 20.f);
  const float K = std::tan(float(M_PI) * std::min(cornerHz, 0.45f * fs_) / fs_);
  sb0_ = (g + K) / (1.f + K);
  sb1_ = (K - g) / (1.f + K);
  sa1_ = (K - 1.f) / (1.f + K);
  // DC group delay of the discrete shelf: Σ over zero and pole, τ = r/(1−r) form
  const float zr = -sb1_ / sb0_, pr = -sa1_;
  sDelay_ = pr / (1.f - pr) - zr / (1.f - zr);
}

void Pipe::setTemperature(float T, bool immediate) {
  Y_ = admittance(area_, T);
  c_ = soundSpeed(T);
  computeLoss(T);
  float D = length_ / soundSpeed(T) * fs_ - a_ / (1.f - a_) - sDelay_;  // remove filters' DC group delay
  if (std::fabs(D - std::round(D)) < 1e-3f) D = std::round(D);  // exact taps when integral
  clamped_ = D < 2.f;
  D = std::min(std::max(D, 2.f), float(mask_ - 6));
  Dtarget_ = D;
  if (immediate) { D_ = D; glide_ = 0; }
  else { glide_ = 1024; dD_ = (Dtarget_ - D_) / glide_; }
}

float Pipe::read(const std::vector<float>& b) const {
  const int n0 = int(std::floor(D_)) - 1;
  const float x = D_ - float(n0);  // in [1,2)
  const float h0 = -(x - 1) * (x - 2) * (x - 3) / 6.f;
  const float h1 = x * (x - 2) * (x - 3) / 2.f;
  const float h2 = -x * (x - 1) * (x - 3) / 2.f;
  const float h3 = x * (x - 1) * (x - 2) / 6.f;
  return h0 * b[(w_ - n0) & mask_] + h1 * b[(w_ - n0 - 1) & mask_] +
         h2 * b[(w_ - n0 - 2) & mask_] + h3 * b[(w_ - n0 - 3) & mask_];
}

void Pipe::tick() {
  bufR_[w_] = inA_;
  bufL_[w_] = inB_;
  w_ = (w_ + 1) & mask_;
  if (glide_ > 0) { D_ += dD_; if (--glide_ == 0) D_ = Dtarget_; }
  const float b = g_ * (1.f - a_);
  lpR_ = b * read(bufR_) + a_ * lpR_;
  lpL_ = b * read(bufL_) + a_ * lpL_;
  if (abs_) {
    const float yR = sb0_ * lpR_ + sb1_ * sxR_ - sa1_ * syR_;
    const float yL = sb0_ * lpL_ + sb1_ * sxL_ - sa1_ * syL_;
    sxR_ = lpR_; syR_ = yR; sxL_ = lpL_; syL_ = yL;
    outB_ = yR;
    outA_ = yL;
  } else {
    outB_ = lpR_;
    outA_ = lpL_;
  }
}

double Pipe::energy() const {
  double e = 0;
  const int n = int(std::ceil(D_ - 1e-4f));
  for (int d = 1; d <= n; ++d) {
    const float r = bufR_[(w_ - d) & mask_], l = bufL_[(w_ - d) & mask_];
    e += double(r) * r + double(l) * l;
  }
  return e * Y_;
}

}  // namespace es::wg
