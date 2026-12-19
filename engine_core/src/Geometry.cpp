#include "es/EngineSpec.h"
#include <cmath>

namespace es {

static float wrap360(float x) {
  x = std::fmod(x, 360.f);
  return x < 0 ? x + 360.f : x;
}

float boreAxisDeg(const EngineSpec& e, int cyl) {
  const int b = cyl < (int)e.bank.size() ? e.bank[cyl] : 0;
  switch (e.layout) {
    case Layout::V: return b == 0 ? e.bankAngleDeg * 0.5f : -e.bankAngleDeg * 0.5f;
    case Layout::Flat: return b == 0 ? 90.f : -90.f;
    default: return 0.f;
  }
}

std::vector<float> firingAngles(const EngineSpec& e) {
  const int n = e.cylinders;
  if (n < 1 || (int)e.crankPinDeg.size() != n || (int)e.firingOrder.size() != n) return {};
  std::vector<float> best;
  float bestMaxGap = 1e9f;
  for (int rot : {1, -1}) {
    std::vector<float> tdc(n);
    for (int c = 0; c < n; ++c) tdc[c] = wrap360(rot * (boreAxisDeg(e, c) - e.crankPinDeg[c]));
    const float base = tdc[e.firingOrder[0] - 1];
    // Each later cylinder in order fires on the first or second revolution.
    const unsigned combos = 1u << (n - 1);
    for (unsigned m = 0; m < combos; ++m) {
      std::vector<float> seq(n);
      seq[0] = 0;
      bool ok = true;
      for (int k = 1; k < n && ok; ++k) {
        seq[k] = wrap360(tdc[e.firingOrder[k] - 1] - base) + ((m >> (k - 1)) & 1u ? 360.f : 0.f);
        ok = seq[k] > seq[k - 1] + 1e-3f && seq[k] < 720.f - 1e-3f;
      }
      if (!ok) continue;
      float maxGap = 720.f - seq[n - 1];
      for (int k = 1; k < n; ++k) maxGap = std::fmax(maxGap, seq[k] - seq[k - 1]);
      if (maxGap < bestMaxGap - 1e-3f) {
        bestMaxGap = maxGap;
        best.assign(n, 0.f);
        for (int k = 0; k < n; ++k) best[e.firingOrder[k] - 1] = seq[k];
      }
    }
  }
  return best;
}

float displacement(const EngineSpec& e) {
  return float(M_PI) * 0.25f * e.bore * e.bore * e.stroke * e.cylinders;
}

float cylinderVolume(const EngineSpec& e, float deg) {
  const float area = float(M_PI) * 0.25f * e.bore * e.bore;
  const float vd = area * e.stroke;
  const float vc = vd / (e.compressionRatio - 1.f);
  const float r = 0.5f * e.stroke, l = e.conRod;
  const float th = deg * float(M_PI) / 180.f;
  const float s = std::sin(th);
  const float x = r * std::cos(th) + std::sqrt(l * l - r * r * s * s);  // pin-to-piston axis
  return vc + area * (r + l - x);
}

VolumeSlope cylinderVolumeSlope(const EngineSpec& e, float deg) {
  const float area = float(M_PI) * 0.25f * e.bore * e.bore;
  const float vc = area * e.stroke / (e.compressionRatio - 1.f);
  const float r = 0.5f * e.stroke, l = e.conRod;
  const float th = deg * float(M_PI) / 180.f;
  const float s = std::sin(th), c = std::cos(th);
  const float q = std::sqrt(l * l - r * r * s * s);
  const float x = r * c + q;
  const float dx = -r * s - r * r * s * c / q;
  const float d2x = -r * c - r * r * (c * c - s * s) / q - r * r * r * r * s * s * c * c / (q * q * q);
  return {vc + area * (r + l - x), -area * dx, -area * d2x};
}

}  // namespace es

#include "es/IntakeSpec.h"
#include <algorithm>
namespace es {
IntakeSpec defaultIntake(const EngineSpec& e) {
  const float dispL = displacement(e) * 1000.f;
  const float s = std::sqrt(std::max(dispL, 0.1f) / 2.f);  // flow area scale re a 2 L engine
  IntakeSpec in;
  in.runner = {0.30f, 0.42f * e.bore};
  in.plenumVolume = std::max(0.0004f, 1.0e-3f * dispL);
  in.throttleDiameter = 0.060f * std::sqrt(s);
  in.duct = {0.40f, 0.070f * std::sqrt(s)};
  in.airboxVolume = 0.002f + 3.0e-3f * dispL;
  in.snorkel = {0.25f, 0.060f * std::sqrt(s)};
  return in;
}
}  // namespace es

namespace es {
// Wall-film defaults. Priors inside the ranges the x-tau literature reports for a
// warm engine (Aquino, SAE 810494; Hendricks and Sorenson, SAE 900616): port
// injection X ~0.2-0.4 with tau ~0.1-0.5 s; a carburettor wets the whole
// manifold (more film, slower); direct injection only the piston crown.
float filmFraction(const FuelSpec& f) {
  if (f.filmX >= 0.f) return f.filmX;
  switch (f.system) {
    case FuelSystem::Carburettor: return 0.5f;
    case FuelSystem::Direct: return 0.05f;
    default: return 0.25f;
  }
}
float filmTau(const FuelSpec& f) {
  if (f.filmTauS > 0.f) return f.filmTauS;
  switch (f.system) {
    case FuelSystem::Carburettor: return 0.5f;
    case FuelSystem::Direct: return 0.05f;
    default: return 0.2f;
  }
}
}  // namespace es
