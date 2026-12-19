#include "es/wg/Junction.h"
#include <cmath>

namespace es::wg {

float scatter(const float* Y, const float* in, float* out, int n, float Usrc, float Yext) {
  float num = Usrc, den = Yext;
  for (int i = 0; i < n; ++i) { num += 2.f * Y[i] * in[i]; den += Y[i]; }
  const float pj = den > 0.f ? num / den : 0.f;
  for (int i = 0; i < n; ++i) out[i] = pj - in[i];
  return pj;
}

OpenEnd::OpenEnd(float radius, float fs, float c) : radius_(radius), fs_(fs) { setSoundSpeed(c); }

void OpenEnd::setSoundSpeed(float c) {
  const float fc = c / (2.f * float(M_PI) * radius_);
  a_ = std::exp(-2.f * float(M_PI) * fc / fs_);
}

float OpenEnd::process(float pIn, float Y, float k) {
  lp_ = (1.f - a_) * pIn + a_ * lp_;
  const float pOut = -k * lp_;
  const float U = Y * (pIn - pOut);
  rad_ = 1.2f / (4.f * float(M_PI)) * (U - U_) * fs_;
  U_ = U;
  return pOut;
}

}  // namespace es::wg
