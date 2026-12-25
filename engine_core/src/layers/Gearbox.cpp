#include "es/layers/Gearbox.h"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace es {
namespace {
constexpr double kTau = 6.283185307179586;
constexpr int kEvery = 64;  // samples between looks at what it is doing
// (within 0.0002: fifteen of them a sample)
float sine(double turns) {
  float x = float(turns - double(int(turns + 0.5)));  // -0.5 .. 0.5 of a turn (turns: 0 or more)
  if (x > 0.25f) x = 0.5f - x; else if (x < -0.25f) x = -0.5f - x;
  const float q = x * x;
  return x * (6.2831850f + q * (-41.341481f + q * (81.602005f + q * -76.574959f + q * q * 39.7f)));
}
float fadeHigh(float hz) { return std::clamp((18000.f - hz) / 3000.f, 0.f, 1.f); }
// a mesh's tones: the teeth's order, twice and three times it, and the shaft's order either side (priors, as Motor's)
constexpr float kRel[5] = {1.f, 0.35f, 0.15f, 0.18f, 0.18f};
// the play in the whole driveline, at the crank; how much of a knock's energy leaves as sound; what is left of the
// shafts' difference in speed when a synchroniser, or a dog, goes home; the clutch disc and input shaft (priors)
constexpr float kLash = 0.05f, kHeard = 1.5e-6f, kSynchro = 0.10f, kDog = 0.30f, kDiscJ = 0.004f;
constexpr int kIn = 23, kLay = 31;                  // an inline box's input pair, always in mesh (priors)
constexpr int kRing = 135, kPinion = 10;            // starter: flywheel and pinion teeth (priors)
constexpr float kPlanet = 5.f * 11.f * 43.f / 54.f;  // its 5:1 planetary gear's teeth a turn of the pinion: sun 11, ring 43 (priors)
}  // namespace

std::pair<int, int> Gearbox::teeth(float ratio, int sum) {
  std::pair<int, int> best{1, 1};
  float least = 1e9f;
  for (int a = 9; a <= sum; ++a)
    for (int b = 9; b <= 4 * sum; ++b) {
      if (std::abs(a + b - sum) > 6 || std::gcd(a, b) != 1) continue;
      const float off = std::fabs(float(b) / float(a) / ratio - 1.f) + 0.001f * float(std::abs(a + b - sum));
      if (off < least) { least = off; best = {a, b}; }
    }
  return best;
}

float Gearbox::masudaDb(float helixDeg, float ratio, float v, float watts) {
  // T. Masuda, T. Abe, K. Hattori, "Prediction method of gear noise considering the influence of the tooth flank finishing
  // method", J. Vib. Acoust. 108 (1986), as given by Menkuc et al., Int. J. Automotive Sci. Tech. 5(2), 2021, eq. 2. X, the teeth's
  // vibration over their static deflection, is 0.52 in the latter's worked case (24/74 teeth of 3 mm, 500 N·m, 4000 rpm, ISO
  // quality 6: 89.6 dB(A)). Contact ratio 1.6.
  const float u = std::max(ratio, 1.f / std::max(ratio, 1e-3f));
  const float shape = 20.f * (1.f - std::tan(0.5f * helixDeg * 0.0174533f)) * std::pow(u, 0.125f) / std::pow(1.6f, 0.25f);
  return shape * std::sqrt((5.56f + std::sqrt(std::max(v, 0.f))) / 5.56f) + 20.f * std::log10(std::max(watts / 745.7f, 1e-6f)) - 5.7f + 20.f;
}

Gearbox::Gearbox(const EngineSpec& e, const CarSpec& c, float fs) : e_(e), car_(c), fs_(fs) {
  for (float g : c.gearRatios) teeth_.push_back(teeth(c.inlineShafts ? g * float(kIn) / float(kLay) : g, 56).first);
  final_ = teeth(c.finalDrive, c.inlineShafts ? 52 : 78).first;
  // the casing: two dull modes a knock excites (the box on its mounts, the shafts), four of its walls (an aluminium
  // casing's: priors)
  const float hz[kModes] = {170.f, 390.f, 820.f, 1450.f, 2500.f, 4100.f}, q[kModes] = {6.f, 9.f, 16.f, 18.f, 20.f, 22.f};
  for (int k = 0; k < kModes; ++k) {
    Mode& m = modes_[k];
    m.hz = hz[k]; m.q = q[k];
    m.tau = q[k] / float(M_PI * hz[k]);
    m.r = std::exp(-1.f / (m.tau * fs));
    m.c = std::cos(float(kTau) * hz[k] / fs); m.s = std::sin(float(kTau) * hz[k] / fs);
  }
}

float Gearbox::casing(float hz) const {
  // (about 1 in the mean square over the band the teeth sound in, 8 dB up at a mode)
  float g = 0.45f;
  for (int k = 2; k < kModes; ++k) {
    const float x = modes_[k].q * 0.35f * (hz / modes_[k].hz - modes_[k].hz / std::max(hz, 1.f));
    g += 5.f / (1.f + x * x);
  }
  return std::sqrt(std::min(g, 6.f));
}

void Gearbox::setMesh(Mesh& m, int z, float ratio, float helix, float shaftHz, float watts) {
  m.z = z; m.ratio = ratio; m.helix = helix;
  m.shaftHz = shaftHz;
  m.hz = shaftHz * float(z);
  const float v = float(M_PI) * 0.0025f * m.hz;  // (teeth of 2.5 mm module)
  const float p = watts > 0.f && m.hz > 5.f ? 2e-5f * std::pow(10.f, masudaDb(helix, ratio, v, watts) / 20.f) * 1.414f : 0.f;
  const float hz[kTones] = {m.hz, 2.f * m.hz, 3.f * m.hz, m.hz - shaftHz, m.hz + shaftHz};
  for (int k = 0; k < kTones; ++k) m.want[k] = p * 0.90f * kRel[k] * casing(hz[k]) * fadeHigh(hz[k]);
}

void Gearbox::knock(float joules, int from) {
  // the sound's energy at 1 m, spread over the modes: a decaying sine's is amplitude² tau / 4
  const float each = 413.f * kHeard * std::max(joules, 0.f) / float(4.0 * M_PI) / float(kModes - from);
  for (int k = from; k < kModes; ++k) modes_[k].re += std::sqrt(4.f * each / modes_[k].tau);
}

void Gearbox::pre(const EngineState& s, Network&) {
  out_ = 0.f;
  if (e_.motor.fitted) return;
  if ((count_++ & (kEvery - 1)) == 0) {
    const int gears = int(car_.gearRatios.size());
    const int gear = std::clamp(s.gear, 0, gears);
    const float r0 = s.reverse ? car_.gearRatios[0] : gear > 0 ? car_.gearRatios[size_t(gear - 1)] : 0.f;
    // the final drive's pinion turns with the driven wheels: the axle nearer to what the engine turns
    float pinion = std::fabs(s.outputShaftOmega);
    if (s.tyres[0].load + s.tyres[1].load + s.tyres[2].load + s.tyres[3].load > 0.f && r0 > 0.f) {
      float best = 1e9f;
      for (int a = 0; a < 2; ++a) {
        float w = 0.f;
        for (int i = 2 * a; i < 2 * a + 2; ++i) w += 0.5f * s.tyres[i].rollSpeed * (1.f + std::clamp(s.tyres[i].slipRatio, -1.f, 4.f));
        w = w / car_.wheelRadius * car_.finalDrive;
        if (std::fabs(w * r0 - s.omega) < best) { best = std::fabs(w * r0 - s.omega); pinion = w; }
      }
    }
    const float in = pinion * r0, inHz = in / float(kTau), pinHz = pinion / float(kTau);
    // the power through it; oil and bearings load the teeth a little even without (a prior: 1 % of the engine's best)
    peakW_ = std::max(peakW_, std::fabs(s.torqueNm) * s.omega);
    const float W = r0 > 0.f ? std::fabs(s.torqueNm) * in + 0.01f * peakW_ * std::min(in / 300.f, 1.f) : 0.f;
    const int z = teeth_[size_t(gear > 0 ? gear - 1 : 0)];
    const float helix = s.reverse || car_.straightCut ? 0.f : 28.f;
    const bool direct = car_.inlineShafts && !s.reverse && std::fabs(r0 - 1.f) < 0.02f;
    if (r0 <= 0.f || direct) {
      setMesh(m_[0], m_[0].z, 1.f, helix, inHz, 0.f);
      setMesh(m_[1], m_[1].z, 1.f, helix, 0.f, 0.f);
    } else if (car_.inlineShafts) {
      // input shaft to layshaft, always in mesh, then the gear's own pair
      const float lay = inHz * float(kIn) / float(kLay);
      setMesh(m_[0], kIn, float(kLay) / float(kIn), helix, inHz, W);
      setMesh(m_[1], z, r0 * float(kIn) / float(kLay), helix, lay, W);
    } else {
      setMesh(m_[0], z, r0, helix, inHz, W);
      setMesh(m_[1], m_[1].z, 1.f, helix, 0.f, 0.f);
    }
    // (an inline box's final drive is the axle's hypoid, its teeth slanted further)
    setMesh(m_[2], final_, car_.finalDrive, car_.straightCut ? 0.f : car_.inlineShafts ? 40.f : 28.f, pinHz, W);

    // a gear going home
    if (gear != gear_ || s.reverse != reverse_) {
      if (gear > 0 && gear_ > 0) {
        const float was = car_.gearRatios[size_t(gear_ - 1)], d = std::fabs(was - r0) * pinion * (car_.straightCut ? kDog : kSynchro);
        knock(0.5f * kDiscJ * d * d + 0.02f, 0);  // (and the forks and rods: a prior)
      } else if (r0 > 0.f) {
        knock(0.05f, 0);
      }
      gear_ = gear; reverse_ = s.reverse;
    }
    // the driveline's play, crossed by the engine's side as its torque turns round
    if (r0 > 0.f) {
      const float dt = float(kEvery) / fs_;
      lashV_ += s.torqueNm / std::max(e_.inertia, 0.01f) * dt;
      lash_ += lashV_ * dt;
      if (lash_ < 0.f || lash_ > kLash) {
        lash_ = std::clamp(lash_, 0.f, kLash);
        if (std::fabs(lashV_) > 0.8f) knock(0.5f * e_.inertia * lashV_ * lashV_, 0);
        lashV_ = 0.f;
      }
    }
    // the starter
    const bool on = s.starter && !s.running;
    if (on && !starting_) knock(0.4f, 2);  // the pinion thrown into the ring
    starting_ = on;
    start_ += ((on ? 1.f : 0.f) - start_) * std::min(float(kEvery) / fs_ / (on ? 0.04f : 0.15f), 1.f);
    if (on) startHz_ = std::max(s.crankOmega, 0.f) / float(kTau);
    else startHz_ *= 1.f - float(kEvery) / fs_ / 0.25f;  // (let go, its motor runs down)
  }

  float x = 0.f;
  const float k = 1.f / (0.004f * fs_);
  for (Mesh& m : m_) {
    if (m.z == 0) continue;
    m.turns += double(m.shaftHz) / fs_;
    if (m.turns >= 1.0) m.turns -= 1.0;
    const double g = m.turns * m.z, at[kTones] = {g, 2 * g, 3 * g, std::max(g - m.turns, 0.), g + m.turns};
    for (int t = 0; t < kTones; ++t) {
      m.amp[t] += (m.want[t] - m.amp[t]) * k;
      if (m.amp[t] > 1e-7f) x += m.amp[t] * sine(at[t] + 0.19 * t);
    }
  }
  for (Mode& m : modes_) {
    if (std::fabs(m.re) + std::fabs(m.im) < 1e-8f) { m.re = m.im = 0.f; continue; }
    const float re = m.r * (m.re * m.c - m.im * m.s), im = m.r * (m.re * m.s + m.im * m.c);
    m.re = re; m.im = im;
    x += im;
  }
  if (start_ > 1e-4f) {
    // straining as the crank slows against a compression (its speed below the mean); 72 dB at 1 m, a prior
    const float mean = std::max(s.omega, 1.f), strain = starting_ ? std::clamp(1.f + 2.5f * (mean - s.crankOmega) / mean, 0.4f, 2.5f) : 0.3f;
    ring_ += double(startHz_) * kRing / fs_;
    planet_ += double(startHz_) * kRing / kPinion * kPlanet / fs_;
    if (ring_ >= 1.0) ring_ -= 1.0;
    if (planet_ >= 1.0) planet_ -= 1.0;
    const float turning = std::min(startHz_ / 0.5f, 1.f);
    x += 0.080f * start_ * strain * turning * (0.7f * sine(ring_) + 0.45f * sine(2 * ring_) + 0.3f * sine(3 * ring_) + 0.55f * sine(planet_));
  }
  out_ = x;
}

}  // namespace es
