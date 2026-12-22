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
  uAlpha_ = 1.f - std::exp(-1.f / (0.005f * fs));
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

void Pipe::setFiniteAmplitude(bool on) {
  finite_ = on;
  if (!on) return;
  const size_t n = 2 * bufR_.size();  // a deep trough arrives later than the linear wave
  bufR_.assign(n, 0.f);
  bufL_.assign(n, 0.f);
  mask_ = unsigned(n) - 1;
}

// A sample sent now arrives D/(1 + β·p) samples on. The buffer holds the wave by arrival
// time: the slots between the last arrival and this one are filled by a straight line. A
// sample that would arrive before one sent earlier has caught it up, and is absorbed.
void Pipe::send(std::vector<float>& b, Front& f, float p) {
  constexpr float kBeta = (1.35f + 1.f) / (2.f * 1.35f) / 101325.f;  // γ 1.35: hot exhaust gas
  const float at = std::clamp(D_ / (1.f + std::clamp(kBeta * p, -0.4f, 1.f)), 2.f, float(mask_ - 6));
  f.at -= 1.f;
  if (at <= f.at) return;
  const float slope = (p - f.p) / (at - f.at);
  for (int k = std::max(int(std::floor(f.at)) + 1, 1); k <= int(at); ++k)
    b[(w_ + unsigned(k)) & mask_] = f.p + slope * (float(k) - f.at);
  f = {at, p};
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
  if (finite_) {
    send(bufR_, frontR_, inA_);
    send(bufL_, frontL_, inB_);
  } else {
    bufR_[w_] = inA_;
    bufL_[w_] = inB_;
  }
  w_ = (w_ + 1) & mask_;
  if (glide_ > 0) { D_ += dD_; if (--glide_ == 0) D_ = Dtarget_; }
  if (friction_ > 0.f) {
    // flow speed at the middle of the pipe, near enough: the mean of its two ends
    const float u = 0.5f * std::fabs((inA_ - outA_) + (outB_ - inB_)) * Y_ / area_;
    uAbs_ += uAlpha_ * (u - uAbs_);
    if ((count_++ & 15) == 0) turb_ = std::exp(-friction_ * length_ * uAbs_ / (4.f * radius_ * c_));
  }
  const float b = g_ * turb_ * (1.f - a_);
  lpR_ = b * (finite_ ? bufR_[w_] : read(bufR_)) + a_ * lpR_;
  lpL_ = b * (finite_ ? bufL_[w_] : read(bufL_)) + a_ * lpL_;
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
  if (finite_) {
    for (int k = 1; k <= int(frontR_.at); ++k) e += double(bufR_[(w_ + k) & mask_]) * bufR_[(w_ + k) & mask_];
    for (int k = 1; k <= int(frontL_.at); ++k) e += double(bufL_[(w_ + k) & mask_]) * bufL_[(w_ + k) & mask_];
    return e * Y_;
  }
  const int n = int(std::ceil(D_ - 1e-4f));
  for (int d = 1; d <= n; ++d) {
    const float r = bufR_[(w_ - d) & mask_], l = bufL_[(w_ - d) & mask_];
    e += double(r) * r + double(l) * l;
  }
  return e * Y_;
}

}  // namespace es::wg
