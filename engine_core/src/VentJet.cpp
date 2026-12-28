// A blow-off valve's jet (TurboModel.h). In a file of its own, since the fast engine (Direct.h) has it without the turbo's model.
#include "es/TurboModel.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kAtm = 101325.f, kR = 287.f;
}  // namespace

void VentJet::set(const Vent& v, float fs) {
  constexpr float kRho0 = 1.2f, kC = 343.f;
  const float boost = v.chargePa - kAtm;
  if (v.kgS <= 0.f || boost <= 0.f) { scale_ = 0.f; return; }
  const float rho2 = v.chargePa / (kR * 320.f);
  const float uj = v.chargePa > 1.89f * kAtm ? kC : std::min(kC, std::sqrt(2.f * boost / rho2));
  const float Mj = uj / kC;
  const float Aj = v.kgS / (rho2 * uj);
  const float Wj = 1e-4f * Mj * Mj * Mj * Mj * Mj * 0.5f * rho2 * uj * uj * uj * Aj;
  const float prms = std::sqrt(Wj * kRho0 * kC / (4.f * float(M_PI)));
  const float fp = std::clamp(0.2f * uj / 0.022f, 500.f, 0.4f * fs);
  const float q = 0.7f, w0 = 2.f * float(M_PI) * fp / fs, al = std::sin(w0) / (2.f * q);
  const float a0 = 1.f + al;
  b0_ = al / a0; a1_ = -2.f * std::cos(w0) / a0; a2_ = (1.f - al) / a0;
  scale_ = prms * std::sqrt(0.5f * fs / (fp / q));
}

}  // namespace es
