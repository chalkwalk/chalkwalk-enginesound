#include "es/layers/Motor.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr double kTau = 6.283185307179586;
// radial force: multiples of the pole count, relative levels (priors; the slot order strongest,
// after measurements of 8-pole, 48-slot traction motors)
constexpr float kEmLevel[7] = {0.30f, 0.16f, 0.45f, 0.12f, 0.55f, 0.10f, 0.12f};
constexpr int kEmMul[7] = {1, 2, 3, 4, 6, 9, 12};
float fadeHigh(float hz) { return std::clamp((18000.f - hz) / 3000.f, 0.f, 1.f); }  // before the band's edge
float sine(double turns) { return float(std::sin(kTau * (turns - std::floor(turns)))); }
float j1(float x) { const float q = 0.25f * x * x; return 0.5f * x * (1.f - q / 2.f + q * q / 12.f - q * q * q / 144.f); }
float j2(float x) { const float q = 0.25f * x * x; return 0.5f * q * (1.f - q / 3.f + q * q / 24.f - q * q * q / 360.f); }
}  // namespace

Motor::Motor(const EngineSpec& e, float fs) : m_(e.motor), fs_(fs), k_(1.f / (0.01f * fs)) {
  // housing modes: the end plates and gearcase (1.1, 2.4, 4.1 kHz) and the stator's breathing
  // mode, c / (2 pi R) for a steel ring of 90 mm mean radius (9.0 kHz) lowered by the teeth and
  // windings it carries (~1.8x the yoke's mass): 6.7 kHz. Damping 2-3%. Priors.
  const float hz[kModes] = {1100.f, 2400.f, 4100.f, 6700.f}, q[kModes] = {18.f, 20.f, 22.f, 20.f}, g[kModes] = {0.9f, 1.0f, 0.9f, 1.3f};
  for (int i = 0; i < 2; ++i) {
    Unit& u = u_[i];
    u.pwmHz = i == 0 ? m_.pwmFrontHz : m_.pwmRearHz;
    u.torqueShare = i == 0 ? m_.frontShare : 1.f - m_.frontShare;
    for (int k = 0; k < kModes; ++k) {
      const float w = float(kTau) * hz[k] * (i == 0 ? 1.06f : 1.f) / fs_, r = std::exp(-w / (2.f * q[k]));
      Mode& m = u.modes[k];
      m.a1 = -2.f * r * std::cos(w);
      m.a2 = r * r;
      m.b0 = (1.f - r) * std::sqrt(1.f - 2.f * r * std::cos(2.f * w) + r * r);
      m.g = g[k];
    }
  }
}

void Motor::amplitudes(Unit& u, float f) {
  const float load = std::fabs(u.torque), size = std::sqrt(2.f * u.torqueShare);
  const float turning = std::clamp(f / 5.f, 0.f, 1.f);
  // the housing's velocity, and what it radiates, grow with frequency up to ~2 kHz
  auto rad = [](float hz) { return std::min(hz / 2000.f, 1.f); };
  for (int k = 0; k < kEm; ++k) {
    const float hz = f * float(2 * m_.polePairs * kEmMul[k]);
    u.emA[k] = 0.085f * size * kEmLevel[k] * (0.18f + 0.82f * load) * rad(hz) * fadeHigh(hz) * turning;
  }
  // modulation depth: the back-EMF's share of the bus voltage, a little for the windings' drop
  const float base = m_.peakPowerW / std::max(m_.peakTorque, 1.f) / float(kTau);
  const float M = std::clamp(f / base + 0.06f * load, 0.f, 1.f);
  const float fe = f * float(m_.polePairs);
  const float first = j2(1.5708f * M), second = j1(3.1416f * M);
  const float on = u.torque != 0.f || f > 0.5f ? u.on * (0.35f + 0.65f * load) : 0.f;  // (the inverter idles at rest)
  const float hz[kPwm] = {u.pwmHz - 3.f * fe, u.pwmHz + 3.f * fe, 2.f * u.pwmHz, 2.f * u.pwmHz - 2.f * fe, 2.f * u.pwmHz + 2.f * fe};
  const float rel[kPwm] = {first, first, second, 0.5f * second, 0.5f * second};
  for (int k = 0; k < kPwm; ++k) u.pwmA[k] = hz[k] > 200.f ? 0.045f * size * on * rel[k] * fadeHigh(hz[k]) : 0.f;
  // gears: mesh 1 and its harmonics and sidebands, then mesh 2
  const float g1 = f * float(m_.z1), g2 = f * float(m_.z1) / float(m_.z2) * float(m_.z3);
  const float hzG[kGear] = {g1, 2 * g1, 3 * g1, g1 - f, g1 + f, g2, 2 * g2, 3 * g2};
  const float relG[kGear] = {1.f, 0.3f, 0.12f, 0.16f, 0.16f, 0.8f, 0.3f, 0.12f};
  for (int k = 0; k < kGear; ++k)
    u.gearA[k] = 0.05f * size * relG[k] * (0.22f + 0.78f * load) * rad(hzG[k]) * fadeHigh(hzG[k]) * turning;
}

void Motor::pre(const EngineState& s, Network&) {
  out_[0] = out_[1] = 0.f;
  if (!m_.fitted) return;
  // each axle's motor turns with its own wheels: spinning fronts are heard on the front motor
  float axle[2] = {0, 0};
  for (int i = 0; i < 4; ++i) axle[i / 2] += 0.5f * s.tyres[i].rollSpeed * (1.f + std::clamp(s.tyres[i].slipRatio, -1.f, 3.f));
  const float mean = m_.frontShare * axle[0] + (1.f - m_.frontShare) * axle[1];
  // (the torque there is, over the motors that make it)
  const float working = (s.motorOn[0] ? m_.frontShare : 0.f) + (s.motorOn[1] ? 1.f - m_.frontShare : 0.f);
  const float want = working > 0.f ? s.torqueNm / (std::max(m_.peakTorque, 1.f) * working) : 0.f;
  const bool update = (count_++ & 31) == 0;
  for (int i = 0; i < 2; ++i) {
    Unit& u = u_[i];
    if (u.torqueShare <= 0.f) continue;
    const float ratio = mean > 1.f ? std::clamp(axle[i] / mean, 0.f, 3.f) : 1.f;
    // (a motor cut from its wheels runs down in about a second: a prior)
    u.turns += ((s.motorTurns[i] ? 1.f : 0.f) - u.turns) / (0.4f * fs_);
    u.on += ((s.motorOn[i] ? 1.f : 0.f) - u.on) * k_;
    const float f = std::fabs(s.omega) / float(kTau) * ratio * u.turns;
    u.torque += ((s.motorOn[i] ? std::clamp(want, -1.f, 1.f) : 0.f) - u.torque) * k_;
    if (update) amplitudes(u, f);
    u.shaft += double(f) / fs_;
    if (u.shaft >= 1.0) u.shaft -= 1.0;
    u.inter += double(f) * m_.z1 / m_.z2 / fs_;
    if (u.inter >= 1.0) u.inter -= 1.0;
    u.carrier += double(u.pwmHz) / fs_;
    if (u.carrier >= 1.0) u.carrier -= 1.0;

    float x = 0.f;
    for (int k = 0; k < kEm; ++k)
      if (u.emA[k] > 1e-7f) x += u.emA[k] * sine(u.shaft * (2 * m_.polePairs * kEmMul[k]) + 0.13 * k);
    const double el = u.shaft * m_.polePairs;
    if (u.pwmA[0] > 1e-7f) x += u.pwmA[0] * sine(u.carrier - 3 * el);
    if (u.pwmA[1] > 1e-7f) x += u.pwmA[1] * sine(u.carrier + 3 * el + 0.3);
    if (u.pwmA[2] > 1e-7f) x += u.pwmA[2] * sine(2 * u.carrier + 0.1);
    if (u.pwmA[3] > 1e-7f) x += u.pwmA[3] * sine(2 * u.carrier - 2 * el);
    if (u.pwmA[4] > 1e-7f) x += u.pwmA[4] * sine(2 * u.carrier + 2 * el);
    const double m1 = u.shaft * m_.z1, m2 = u.inter * m_.z3;
    const double g[kGear] = {m1, 2 * m1, 3 * m1, m1 - u.shaft, m1 + u.shaft, m2, 2 * m2, 3 * m2};
    for (int k = 0; k < kGear; ++k)
      if (u.gearA[k] > 1e-7f) x += u.gearA[k] * sine(g[k] + 0.21 * k);

    float y = 0.45f * x;
    for (Mode& m : u.modes) {
      const float r = m.b0 * x - m.a1 * m.y1 - m.a2 * m.y2;
      m.y2 = m.y1;
      m.y1 = std::fabs(r) < 1e-20f ? 0.f : r;
      y += m.g * r;
    }
    out_[i] = y;
  }
}

}  // namespace es
