#include "es/layers/Turbo.h"
#include "es/Network.h"
#include "es/layers/Intake.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kAtm = 101325.f, kRho0 = 1.2f, kC = 343.f, kR = 287.f;
constexpr float kTwoPi = 2.f * float(M_PI);
}  // namespace

Turbo::Turbo(const TurboSpec& t, const IntakeSpec& in, float fs, Intake* intake, uint32_t seed)
    : spec_(t), intake_(intake), fs_(fs), rng_(seed) {
  const float Ad = float(M_PI) * 0.25f * in.duct.diameter * in.duct.diameter;
  ductY_ = 2.f * Ad / (kRho0 * kC);  // both directions from the injection point
  rA_ = 1.f - std::exp(-1.f / (0.01f * fs));
  hpA_ = std::exp(-kTwoPi * 1000.f / fs);
  lpA_ = std::exp(-kTwoPi * 12000.f / fs);
  jitA_ = 1.f - std::exp(-kTwoPi * 10.f / fs);
  meanA_ = 1.f - std::exp(-1.f / (0.2f * fs));
  // one-pole low-pass of unit-rms white noise has rms sqrt(a/(2-a)); band-limited noise likewise
  jitNorm_ = 1.f / std::sqrt(jitA_ / (2.f - jitA_));
  {
    std::minstd_rand r(1);
    double e = 0; float hp = 0, x0 = 0, lp = 0;
    for (int i = 0; i < 1 << 16; ++i) {
      const float x = (float(r()) / float(r.max()) * 2.f - 1.f) * 1.732f;
      hp = hpA_ * (hp + x - x0); x0 = x; lp = (1.f - lpA_) * hp + lpA_ * lp; e += double(lp) * lp;
    }
    bandNorm_ = 1.f / float(std::sqrt(e / double(1 << 16)));
  }
}

float Turbo::noise() { return (float(rng_()) / float(rng_.max()) * 2.f - 1.f) * 1.732f; }

void Turbo::pre(const EngineState& s, Network& ex) {
  if (!spec_.fitted) { out_ = 0.f; return; }
  const TurboState& t = s.turbo;
  const float g = gate();

  // turbine restriction in the exhaust
  const float pIn = kAtm + std::max(t.turbineInPa, 0.f);
  const float rhoIn = pIn / (kR * std::max(t.turbineInK, 300.f));
  const float Q = std::max(t.exhaustKgS * (1.f + 2.f * t.wastegate) / rhoIn, 1e-3f);
  const float Rt = (pIn - kAtm) / Q;
  if (!started_) { R_ = Rt; meanKgS_ = t.compressorKgS; started_ = true; }
  R_ += rA_ * (Rt - R_);
  ex.setControlResistance(R_);

  // whine; the shaft speed jitters 0.34 % rms (10 Hz wide), as measured on a real
  // turbo's blade-pass line (Supra dyno reference: 36 Hz at 10.5 kHz)
  jit_ += jitA_ * (noise() - jit_);
  const float fShaft = t.omega / kTwoPi * (1.f + 0.0034f * jit_ * jitNorm_);
  const float fMain = fShaft * float(spec_.mainBlades);
  const float fFull = fShaft * float(spec_.mainBlades + spec_.splitterBlades);
  const float tip = t.omega * 0.5f * spec_.compressorDiameter / kC;
  const float W = 1e-5f * tip * tip * std::max(t.compressorW, 0.f);
  const float amp = std::sqrt(2.f * W * ductY_);
  auto fade = [&](float f) { return std::clamp((0.47f * fs_ - f) / (0.07f * fs_), 0.f, 1.f); };
  phMain_ = std::fmod(phMain_ + double(fMain / fs_), 1.0);
  phFull_ = std::fmod(phFull_ + double(fFull / fs_), 1.0);
  phShaft_ = std::fmod(phShaft_ + double(fShaft / fs_), 1.0);
  const float main = 0.8f * amp * fade(fMain) * std::sin(kTwoPi * float(phMain_));
  const float whine = main + 0.45f * amp * fade(fFull) * std::sin(kTwoPi * float(phFull_)) +
                      0.1f * amp * std::sin(kTwoPi * float(phShaft_));

  // whoosh: the compressor's broadband noise (tip-clearance and turbulent flow),
  // as much power as the tones, spread over 1-12 kHz; with this the tone stands
  // ~12 dB over the broadband around it, as on the Supra reference
  const float w = noise();
  whooshHp_ = hpA_ * (whooshHp_ + w - whooshX_);
  whooshX_ = w;
  whooshLp_ = (1.f - lpA_) * whooshHp_ + lpA_ * whooshLp_;
  const float whoosh = std::sqrt(W * ductY_) * whooshLp_ * bandNorm_;

  // surge: the compressor's flow swings (and reverses) at the flutter rate; its
  // departure from the mean flow is a volume velocity at the compressor, pushed back
  // out through the duct and airbox when the flow reverses
  meanKgS_ += meanA_ * (t.compressorKgS - meanKgS_);
  const float surge = -(t.compressorKgS - meanKgS_) / (kAtm / (kR * 300.f));
  if (intake_) intake_->network().inject(InjectPoint::Compressor, g * (whine + whoosh + surge));
  ex.inject(InjectPoint::Turbine, g * 0.3f * main);

  // blow-off valve: jet noise of the vented flow, heard as a point source
  if (++count_ >= 32 || bovScale_ == 0.f) {
    count_ = 0;
    const float boost = t.chargePa - kAtm;
    if (t.bovKgS > 0.f && boost > 0.f) {
      const float rho2 = t.chargePa / (kR * 320.f);
      const float uj = t.chargePa > 1.89f * kAtm ? kC : std::min(kC, std::sqrt(2.f * boost / rho2));
      const float Mj = uj / kC;
      const float Aj = t.bovKgS / (rho2 * uj);
      const float Wj = 1e-4f * Mj * Mj * Mj * Mj * Mj * 0.5f * rho2 * uj * uj * uj * Aj;
      const float prms = std::sqrt(Wj * kRho0 * kC / (4.f * float(M_PI)));
      const float fp = std::clamp(0.2f * uj / 0.022f, 500.f, 0.4f * fs_);
      const float q = 0.7f, w0 = kTwoPi * fp / fs_, al = std::sin(w0) / (2.f * q);
      const float a0 = 1.f + al;
      b0_ = al / a0; a1_ = -2.f * std::cos(w0) / a0; a2_ = (1.f - al) / a0;
      bovScale_ = prms * std::sqrt(0.5f * fs_ / (fp / q));
    } else {
      bovScale_ = 1e-30f;
    }
  }
  const float x = noise();
  const float y = b0_ * (x - x2_) - a1_ * y1_ - a2_ * y2_;
  x2_ = x1_; x1_ = x; y2_ = y1_; y1_ = y;
  out_ = bovScale_ > 1e-20f ? bovScale_ * y : 0.f;
}

}  // namespace es
