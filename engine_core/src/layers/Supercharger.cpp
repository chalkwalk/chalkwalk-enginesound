#include "es/layers/Supercharger.h"
#include <algorithm>
#include <cmath>

namespace es {

void Supercharger::pre(const EngineState& s, Network&) {
  if (!spec_.fitted || !intake_) return;
  constexpr float kPi = 3.14159265f, kAtm = 101325.f;
  const float hz = s.omega / (2.f * kPi) * spec_.ratio;  // its rotors'
  const float a = 1.f / (0.02f * fs_);
  // (in the thin air behind a throttle that is not open it moves less, and the throttle keeps its noise in)
  flow_ += (spec_.displacement * hz * std::min(s.load, 1.f) - flow_) * a;
  dp_ += (s.blowerPa - dp_) * a;
  const float pass = 2.f * float(spec_.lobes) * hz;  // pockets a second
  phase_ = std::fmod(phase_ + double(pass / fs_), 1.0);
  // The air that rushes back into a pocket to bring it to the pressure ahead, V dp / (g p), and of the flow in, kUneven that comes and
  // goes with the lobes. The rotors' twist spreads each opening over kSpread of the time between two, which weakens the harmonics
  constexpr float kUneven = 0.02f, kSpread = 0.6f, kLeaks = 0.05f;  // (kLeaks: of the rush back, what gets past the rotors to the mouth). All priors
  const float back = flow_ * dp_ / (1.4f * (kAtm + dp_));
  float u = 0.f;
  for (int k = 1; k <= 4; ++k) {
    const float f = pass * float(k);
    const float fade = std::clamp((0.45f * fs_ - f) / (0.1f * fs_), 0.f, 1.f), x = kPi * kSpread * float(k);
    u += fade * (k == 1 ? kUneven * flow_ : 0.f) * std::sin(2.f * kPi * float(phase_));
    u += fade * 2.f * kLeaks * back * std::sin(x) / x * std::sin(2.f * kPi * float(k) * float(phase_));
  }
  intake_->network().inject(InjectPoint::Compressor, gate() * u);
}

}  // namespace es
