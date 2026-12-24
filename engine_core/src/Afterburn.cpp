#include "es/Afterburn.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kAtm = 101325.f, kR = 287.f, kCp = 1100.f, kGamma = 1.3f;
constexpr float kAfr = 14.7f;   // stoichiometric air/fuel, gasoline
constexpr float kLhv = 44e6f;   // J/kg, gasoline lower heating value
constexpr float kAmbient = 300.f;
// Priors (DESIGN §6.1.1), marked as such:
constexpr float kMix = 0.5f;          // share of its neighbour a parcel takes in where the headers meet
constexpr float kFlameLife = 0.005f;  // s a flame lives on in the collector's mixing
// A parcel burns from where it lights outward both ways along the pipe at a
// turbulent flame speed: tau = L/(2·S_T), L its length in the pipe. Prior: S_T
// 10 m/s (a few times the laminar 0.4 m/s in the pipe's turbulence).
constexpr float kFlameSpeed = 10.f;
// Header wall: 1.5 mm steel (ρc = 3.6 MJ/m³K) heated at h ~100 W/m²K: ρ·c·t/h ≈ 50 s.
constexpr float kWallTau = 50.f;
// Catalyst: HC light-off (50 % conversion) near 250-300 °C for a three-way cat,
// ~90 % once warm with oxygen to spare (Heywood, ICE Fundamentals, §11.6).
constexpr float kCatLightK = 550.f, kCatMax = 0.9f;
float area(float d) { return 0.25f * float(M_PI) * d * d; }
float total(const ExhaustCharge& g) { return g.fuel + g.air + g.inert; }
}  // namespace

float Afterburn::popVolume(float heatJ, float p) { return (kGamma - 1.f) / kGamma * heatJ / p; }
float Afterburn::leanLimit(float T) { return std::max(0.1f, 0.7f * (1.f - 0.000721f * (T - 298.f))); }
float Afterburn::richLimit(float T) { return 4.f * (1.f + 0.000721f * (std::max(T, 298.f) - 298.f)); }
bool Afterburn::flammable(const ExhaustCharge& g) {
  const float m = total(g);
  if (g.fuel <= 1e-9f || m <= 0.f || g.air <= 0.f) return false;
  const float ease = std::max(0.2f, 1.f - 0.000721f * (g.T - 298.f));
  return g.fuel * kAfr / m >= leanLimit(g.T) && g.fuel * kAfr / g.air <= richLimit(g.T) &&
         g.air / m >= 0.57f * ease;
}

float Afterburn::ignitionDelay(float T) {
  const float x = 20000.f * (1.f / std::max(T, 300.f) - 1.f / 1200.f);
  return 1e-3f * std::exp(std::min(x, 60.f));
}

Afterburn::Afterburn(const EngineSpec& e, const ExhaustSpec& x, float fs)
    : fs_(fs), ncyl_(std::min(e.cylinders, kMaxCyl)), cat_(x.cat) {
  float hl = 0.f, hd = 0.f;
  for (const auto& h : x.headers) { hl += h.length; hd += h.diameter; }
  if (x.headers.empty()) { hl = 0.5f; hd = 0.04f; }
  else { hl /= float(x.headers.size()); hd /= float(x.headers.size()); }
  const bool twoBanks = x.collector == Collector::PerBank &&
                        std::any_of(e.bank.begin(), e.bank.end(), [](int b) { return b == 1; });
  const float up = twoBanks ? 2.f : 1.f, down = (twoBanks && x.outlets >= 2) ? 2.f : 1.f;
  const float tails = twoBanks && x.outlets >= 2 ? 2.f : float(std::max(1, x.outlets));
  dHead_ = hd; aHead_ = float(ncyl_) * area(hd);
  dSec_ = x.secondary.diameter; aSec_ = up * area(dSec_);
  dCat_ = x.catBody.diameter; aCat_ = up * area(dCat_);
  dMid_ = x.midPipe.diameter; aMid_ = down * area(dMid_);
  const float muffA = x.mufflerVolume / std::max(x.mufflerLength, 0.05f);
  dMuff_ = std::sqrt(4.f * muffA / float(M_PI)); aMuff_ = down * muffA;
  dTail_ = x.tailpipe.diameter; aTail_ = tails * area(dTail_);
  // the brick: coated cordierite, ~0.42 kg/l at ~1000 J/kgK (prior), one per bank
  catJperK_ = std::max(up * area(dCat_) * x.catBody.length * 420.f * 1000.f, 50.f);
  sHead_ = hl;
  sCat0_ = sHead_ + x.secondary.length;
  sCat1_ = sCat0_ + (cat_ ? x.catBody.length : 0.f);
  const float mid = x.midPipe.length + (x.resonator ? 0.6f : 0.f);
  sMuff_ = sCat1_ + mid;
  sTail_ = sMuff_ + x.mufflerLength;
  sEnd_ = sTail_ + x.tailpipe.length;
}

int Afterburn::zoneAt(float s) const {
  if (s < sHead_) return 0;
  if (s < 0.5f * (sCat1_ + sMuff_)) return 1;  // collector, cat, front of the mid pipe
  if (s < sTail_) return 2;
  return 3;
}

float Afterburn::wallAt(float s) const {
  // the walls cool along the system as the gas does: to 0.45 of the header's rise
  // over ambient at the tail (DESIGN §5.3)
  return kAmbient + (wallK_ - kAmbient) * std::exp(-0.8f * s / std::max(sEnd_, 0.5f));
}

float Afterburn::areaAt(float s, float& d) const {
  if (s < sHead_) { d = dHead_; return aHead_; }
  if (s < sCat0_) { d = dSec_; return aSec_; }
  if (s < sCat1_) { d = dCat_; return aCat_; }
  if (s < sMuff_) { d = dMid_; return aMid_; }
  if (s < sTail_) { d = dMuff_; return aMuff_; }
  d = dTail_; return aTail_;
}

void Afterburn::emit(int cyl, const ExhaustCharge& g) {
  const float m = total(g);
  massAcc_ += m;
  heatAcc_ += m * g.T;
  int slot = -1;
  float far = -1.f;
  for (int i = 0; i < kMaxParcels; ++i) {
    if (!parcels_[i].alive) { slot = i; break; }
    if (parcels_[i].s > far) { far = parcels_[i].s; slot = i; }
  }
  Parcel& p = parcels_[slot];
  p = Parcel{};
  p.g = g;
  p.g.front = std::max(g.front, g.T);
  p.cyl = std::min(std::max(cyl, 0), ncyl_ - 1);
  p.alive = true;
}

void Afterburn::ignite(Parcel& p, int zone) {
  float d;
  areaAt(std::min(p.s, sEnd_ - 1e-4f), d);
  const float length = total(p.g) * kR * std::max(p.g.T, 250.f) / kAtm / area(d);
  const float tau = std::clamp(length / (2.f * kFlameSpeed), 0.001f, 0.03f);
  const float burn = std::min(p.g.fuel, p.g.air / kAfr);
  const float Q = burn * kLhv;
  const float m = total(p.g);
  p.g.fuel -= burn;
  p.g.air -= burn * kAfr;
  p.g.inert += burn * (1.f + kAfr);
  if (m > 0.f) p.g.T += Q / (m * kCp);
  p.g.flame = false;
  p.ign = 0.f;
  if (Q < 0.02f) return;  // a trace: no audible pop
  stats_.pops++;
  stats_.heatJ += Q;
  stats_.byZone[zone]++;
  if (nPops_ < kMaxPops) {
    Pop& q = pops_[nPops_++];
    q.zone = zone; q.cyl = p.cyl; q.i = 0; q.len = std::max(4, int(tau * fs_)); q.dv = popVolume(Q);
  }
}

void Afterburn::tick(float dt) {
  // the exhaust's mean flow and its gas temperature, and the walls following it
  const float a = 1.f - std::exp(-dt / 0.05f);
  mdot_ += (massAcc_ / dt - mdot_) * a;
  // the gas temperature moves with each charge that arrives (mass-weighted over
  // ~0.5 s of flow); with no flow for a while it falls to ambient
  if (massAcc_ > 0.f) {
    sinceFlow_ = 0.f;
    const float w = 1.f - std::exp(-massAcc_ / std::max(mdot_ * 0.5f, 1e-6f));
    gasK_ += (heatAcc_ / massAcc_ - gasK_) * w;
  } else if ((sinceFlow_ += dt) > 0.2f) {
    gasK_ += (kAmbient - gasK_) * (1.f - std::exp(-dt / 0.5f));
  }
  wallK_ += (gasK_ - wallK_) * (1.f - std::exp(-dt / kWallTau));
  massAcc_ = heatAcc_ = 0.f;

  for (auto& p : parcels_) {
    if (!p.alive) continue;
    float T = std::max(p.g.T, 250.f);
    float d;
    const float A = areaAt(p.s, d);
    const float rho = kAtm / (kR * T);
    const float u = mdot_ / (rho * A);
    const float s0 = p.s;
    p.s += u * dt;
    // heat exchange with the wall: Dittus–Boelter, Nu = 0.023 Re^0.8 Pr^0.4
    // (laminar floor 3.66), air properties by power law in T
    const float mu = 1.716e-5f * std::pow(T / 273.f, 0.7f);
    const float k = 0.0241f * std::pow(T / 273.f, 0.81f);
    const float Re = rho * u * d / mu;
    const float Nu = std::max(3.66f, 0.023f * std::pow(Re, 0.8f) * 0.867f);
    const float h = Nu * k / d;
    const float tauH = rho * kCp * d / (4.f * h);
    const float toWall = 1.f - std::exp(-dt / tauH);
    p.g.front += (wallAt(p.s) - p.g.front) * toWall;
    T += (wallAt(p.s) - T) * toWall;
    p.g.T = T;

    // where the headers meet, a parcel mixes with the one before it
    bool justMixed = false;
    float hotKick = 0.f;
    if (!p.mixed && p.s >= sHead_) {
      p.mixed = justMixed = true;
      if (plugValid_) {
        // ignition starts where the two meet, on the hotter side, while they mix: this one's front, the first
        // gas out of its cylinder, against the last of the one before
        hotKick = kFlameLife / ignitionDelay(std::max(p.g.front, plug_.T));
        const float mp = total(p.g), mq = total(plug_);
        if (mq > 0.f) {
          const float r = mp / mq;
          p.g.fuel = (1.f - kMix) * p.g.fuel + kMix * plug_.fuel * r;
          p.g.air = (1.f - kMix) * p.g.air + kMix * plug_.air * r;
          p.g.inert = (1.f - kMix) * p.g.inert + kMix * plug_.inert * r;
          p.g.T = (1.f - kMix) * p.g.T + kMix * plug_.T;
        }
      }
    }
    // a lit catalyst oxidises fuel quietly where there is oxygen for it
    if (cat_ && !p.catDone && p.s >= sCat0_) {
      p.catDone = true;
      if (catK_ <= 0.f) catK_ = wallAt(sCat0_);
      const float lit = 1.f / (1.f + std::exp(-(catK_ - kCatLightK) / 25.f));
      const float ox = kCatMax * lit * std::min(p.g.fuel, p.g.air / kAfr);
      // its fine channels bring the gas to the brick's own temperature, and the brick takes the
      // heat: hundreds of J/K against a fraction of a gram of gas
      const float m = total(p.g);
      catK_ += (m * kCp * (p.g.T - catK_) + ox * kLhv) / catJperK_;
      p.g.T = catK_;
      if (ox > 0.f) {
        p.g.fuel -= ox; p.g.air -= ox * kAfr; p.g.inert += ox * (1.f + kAfr);
        stats_.catJ += ox * kLhv;
      }
    }
    const int zone = zoneAt(std::max(s0, std::min(p.s, sEnd_ - 1e-4f)));
    if (p.s >= sEnd_) {
      // leaving: the outside air makes any fuel flammable; it lights only if
      // still burning or hot enough for the few ms it takes to mix
      // (outside air only dilutes the fuel: it must be lean-flammable as it is)
      if (p.g.fuel > 1e-9f) {
        const bool lean = p.g.fuel * kAfr / total(p.g) >= leanLimit(p.g.T);
        if (lean && (p.g.flame || 0.005f / ignitionDelay(p.g.T) >= 1.f)) {
          p.g.air = std::max(p.g.air, p.g.fuel * kAfr);
          ignite(p, 3);
        } else {
          stats_.ventedKg += p.g.fuel;
        }
      }
      p.alive = false;
      continue;
    }
    if (p.g.fuel > 1e-9f) {
      const bool canBurn = flammable(p.g);
      bool flameNear = p.g.flame;
      if (justMixed && plugValid_ && plug_.flame) flameNear = true;
      if (canBurn) {
        if (flameNear) ignite(p, zone);
        else {
          p.ign += hotKick + dt / ignitionDelay(p.g.T);
          if (p.ign >= 1.f) ignite(p, zone);
        }
      }
    }
    if (justMixed) {
      plug_ = p.g;
      plugValid_ = true;
      plugAge_ = 0.f;
      p.g.flame = false;  // a flame that did not light its mixture dies in the collector
    }
    if (p.mixed && p.g.fuel <= 1e-9f) p.alive = false;  // nothing left to burn
  }
  // a flame carried in the collector's gas lasts only a moment
  plugAge_ += dt;
  if (plugAge_ > kFlameLife) plug_.flame = false;
}

void Afterburn::step(Network& net, float gate) {
  if (++tickCount_ >= kTick) {
    tickCount_ = 0;
    tick(float(kTick) / fs_);
  }
  float Uc[kMaxCyl] = {};
  float Uz[4] = {};
  for (int i = 0; i < nPops_;) {
    Pop& q = pops_[i];
    const float w = (1.f - std::cos(2.f * float(M_PI) * (q.i + 0.5f) / q.len)) * fs_ / q.len;
    const float U = q.dv * w;
    if (q.zone == 0) Uc[q.cyl] += U;
    else Uz[q.zone] += U;
    if (++q.i >= q.len) pops_[i] = pops_[--nPops_];
    else ++i;
  }
  for (int c = 0; c < ncyl_; ++c) net.setValveFlow(c, gate * Uc[c]);
  net.inject(InjectPoint::Collector, gate * Uz[1]);
  net.inject(InjectPoint::Muffler, gate * Uz[2]);
  net.inject(InjectPoint::Tailpipe, gate * Uz[3]);
}

}  // namespace es
