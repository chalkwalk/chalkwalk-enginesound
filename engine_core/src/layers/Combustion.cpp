#include "es/layers/Combustion.h"
#include <algorithm>
#include <cmath>

namespace es {
namespace {
constexpr float kAtm = 101325.f, kGamma = 1.3f;
// The burn (Wiebe, a = 5, m = 2: 10% burned at 0.276 of its length, 50% at
// 0.518, 90% at 0.772). Its length in crank degrees: 10-90% takes ~20 degrees
// at medium speed and part load (MIT 2.61 lecture 9: 0-10% ~15, 0-90% ~35),
// so 40.3 degrees at 2000 rpm, growing about as rpm^0.2 (same source). The
// spark is at MBT: 50% burned 8 degrees after TDC (SAE 2012-01-0902: 7-9).
constexpr float kBurnRefDeg = 40.3f, kBurnRefRpm = 2000.f, kCa50 = 8.f, kWiebe50 = 0.518f;
constexpr float kAfr = 14.7f, kChargeK = 330.f, kR = 287.f;
// Dilution by residual gas (DESIGN §6.1.1). The residual fraction of an ideal
// throttled cycle, x_r = (1/r)(p_e/p_i)^(1/γ) (Heywood, ICE Fundamentals §5.5);
// the laminar flame speed it leaves, S_L/S_L0 = 1 − 2.06·x^0.77 (Metghalchi and
// Keck, Combust. Flame 48, 1982).
float residualFraction(float rc, float pIntake) {
  return std::clamp(std::pow(101325.f / std::max(pIntake, 5000.f), 1.f / kGamma) / rc, 0.02f, 0.6f);
}
float flameSpeedRatio(float xr) { return std::max(0.03f, 1.f - 2.06f * std::pow(xr, 0.77f)); }
// burnDegrees is measured at part load (MIT 2.61: 2000 rpm, ~0.5 atm), so with
// that dilution already in it; more dilution lengthens the burn as 1/sqrt(S_L)
// (prior: the flame's early, laminar-like growth dominates the spread)
constexpr float kRefFlame = 0.47f;  // flameSpeedRatio at r = 10, 0.5 atm
// Misfire with dilution: prior, from none at S_L/S_L0 = 0.2 to every cycle at 0.05
// (combustion becomes unstable towards ~30 % residual, Heywood §9.4)
// A late burn slows as the cylinder expands: S_L ∝ T_u^α·p^β (Metghalchi and
// Keck: α = 2.18, β = −0.16 at φ = 1), with the unburned gas isentropic
// (T ∝ ρ^(γ−1), p ∝ ρ^γ), so S_L ∝ ρ^(α(γ−1) + βγ) = ρ^0.446. The burn is
// advanced against the one an MBT spark would make: where the volume is larger
// than it would be at the same progress, it goes slower; at MBT it is unchanged.
constexpr float kExpansionExp = 2.18f * (kGamma - 1.f) - 0.16f * kGamma;
// Rich misfire limit of a spark-ignition charge, φ ~2 (prior; Heywood §9.4 gives
// the rich side of stable combustion near φ 1.6-2)
constexpr float kRichMisfire = 2.f;
float misfireChance(float f) { return std::clamp((0.2f - f) / 0.15f, 0.f, 1.f); }
float burnDegrees(float rpm) { return kBurnRefDeg * std::pow(std::max(rpm, 300.f) / kBurnRefRpm, 0.2f); }
float wiebe(float x) {            // mass fraction burned, x in [0,1]
  x = std::min(std::max(x, 0.f), 1.f);
  return 1.f - std::exp(-5.f * x * x * x);
}
double wrap720(double a) {
  a = std::fmod(a, 720.0);
  return a < 0 ? a + 720.0 : a;
}
}  // namespace

Combustion::Combustion(const EngineSpec& e, float fs, CombustionParams p, const ExhaustSpec& x)
    : e_(e), prm_(p), fs_(fs), dt_(1.f / fs), rng_(p.seed), after_(e, x, fs),
      filmX_(filmFraction(e.fuel)), filmTau_(filmTau(e.fuel)) {
  fire_ = firingAngles(e);
  if ((int)fire_.size() != e.cylinders) fire_.assign(e.cylinders, 0.f);
  cyl_.assign(e.cylinders, {});
  for (auto& c : cyl_) { c.V = cylinderVolume(e_, 180.f); c.film = -1.f; }
  // each cylinder's fixed charge difference, from the seed (its own stream, so
  // the cycle-by-cycle draws are unchanged)
  {
    std::minstd_rand r(p.seed * 2654435761u + 12345u);
    auto u = [&] { return float(r()) / float(r.max()); };
    for (auto& c : cyl_) {
      const float u1 = std::max(u(), 1e-7f), u2 = u();
      c.trimDraw = std::clamp(std::sqrt(-2.f * std::log(u1)) * std::cos(2.f * float(M_PI) * u2), -2.5f, 2.5f);
    }
  }
  dv_ = 0.32f * e.bore;                                   // exhaust valve head diameter
  portArea_ = 2.f * float(M_PI) * 0.25f * dv_ * dv_;      // two valves
  evoLog_.reserve(1024);
  refill_ = 1.f - std::exp(-dt_ / 0.003f);
  // reciprocating mass per cylinder: piston, pin and rings (~0.42 kg) and a
  // third of the rod (~0.2 kg) for a typical 86 mm road engine, scaled with bore³
  recipMass_ = 0.63f * std::pow(e.bore / 0.086f, 3.f);
  pistonArea_ = 0.25f * float(M_PI) * e.bore * e.bore;
}

float Combustion::uni() { return float(rng_()) / float(rng_.max()); }
float Combustion::gauss() {
  float u1 = std::max(uni(), 1e-7f), u2 = uni();
  return std::sqrt(-2.f * std::log(u1)) * std::cos(2.f * float(M_PI) * u2);
}

float Combustion::valveLift(float local) const {
  const float a = e_.valves.evoDeg, b = e_.valves.evcDeg;
  if (local < a || local > b) return 0.f;
  const float s = std::sin(float(M_PI) * (local - a) / (b - a));
  return s * s;
}

void Combustion::pre(const EngineState& s, Network& net) {
  const float load = std::max(s.load, 0.f);
  const float trapped = manifoldPressure(load);
  const float cov = prm_.covIdle + (prm_.covLoad - prm_.covIdle) * std::min(load, 1.f);
  const float vTdc = cylinderVolume(e_, 0.f);
  const float vIvc = cylinderVolume(e_, e_.valves.ivcDeg);

  // the burn's progress, one sample on at angle a (deg after firing TDC)
  const float degPerSample = 6.f * s.rpm * dt_;
  auto burnt = [&](Cyl& k, float a) {
    if (a >= k.burnStart && k.xp < 1.f) {
      const float vMbt = cylinderVolume(e_, k.mbtStart + k.xp * k.burnDeg);
      k.xp += degPerSample / k.burnDeg * std::pow(vMbt / cylinderVolume(e_, a), kExpansionExp);
    }
    return wiebe(k.xp);
  };

  crankTorque_ = 0;
  for (int c = 0; c < e_.cylinders; ++c) {
    Cyl& k = cyl_[c];
    const double local = wrap720(s.crankDeg - fire_[c]);
    if (local >= e_.valves.ivcDeg && k.prevLocal < e_.valves.ivcDeg) {
      // inlet valve closes: this cycle's charge, fuelling and burn are decided
      const float xr = residualFraction(e_.compressionRatio, trapped);
      k.residual = xr;
      k.air = (1.f - xr) * trapped * vIvc / (kR * kChargeK) * (1.f + prm_.cylinderTrim * k.trimDraw);
      // metered fuel: injection holds stoichiometric; a carburettor's idle circuit
      // at a closed throttle meters by the manifold depression, sqrt(Δp), while the
      // air past the plate is choked, so it runs rich as the vacuum deepens
      float phiMeter = 1.f;
      if (e_.fuel.system == FuelSystem::Carburettor && s.throttle < 0.05f)
        phiMeter = std::clamp(std::sqrt(std::max(kAtm - s.manifoldPa, 0.f) / (0.7f * kAtm)), 1.f, 1.5f);
      const float metered = (s.fuelCut || !s.running) ? 0.f : phiMeter * k.air / kAfr;
      // the wall film (x-tau): a fraction X lands on the wall, the film evaporates
      // with time constant tau into the cylinder's charge
      const float cycleS = 120.f / std::max(s.rpm, 100.f);
      const float evapShare = 1.f - std::exp(-cycleS / filmTau_);
      if (k.film < 0.f) k.film = filmX_ * metered / evapShare;  // start warm, settled
      const float evap = k.film * evapShare;
      k.film += filmX_ * metered - evap;
      k.fuel = (1.f - filmX_) * metered + evap;
      const float phi = k.air > 0.f ? k.fuel * kAfr / k.air : 0.f;
      const float f = flameSpeedRatio(xr);
      const bool diluted = uni() < misfireChance(f);
      k.fired = s.running && !s.sparkCut && k.fuel > 0.f && phi >= Afterburn::leanLimit(kChargeK) &&
                phi <= kRichMisfire && !diluted;
      if (k.fired) ++counts_.fired;
      else if (k.fuel <= 0.f || !s.running) ++counts_.noFuel;
      else if (s.sparkCut) ++counts_.spark;
      else if (phi < Afterburn::leanLimit(kChargeK)) ++counts_.lean;
      else if (phi > kRichMisfire) ++counts_.rich;
      else ++counts_.diluted;
      // heat released in proportion to the engine's full-load bmep (its charge),
      // and to the fuel when lean
      k.burnScale = k.fired ? std::max(0.f, 3.0f * (e_.peakBmep / 1.1e6f) * (1.f + cov * gauss()) *
                                                (1.f + prm_.cylinderTrim * k.trimDraw) * std::min(phi, 1.f))
                            : 0.f;
      // the spark at MBT for this speed (plus any retard); each cycle's flame grows
      // faster or slower (early flame development varies most: MIT 2.61 lecture 10),
      // so the slow cycles also burn late. Prior: its spread is twice the burn
      // strength's (cycle variation 8% at idle: CA50 spread ~3 degrees).
      const float burn = burnDegrees(s.rpm) * std::sqrt(std::max(1.f, kRefFlame / f));
      k.burnStart = kCa50 - kWiebe50 * burn + s.retardDeg;
      k.mbtStart = k.burnStart - s.retardDeg;
      k.xp = 0.f;
      k.burnDeg = burn * std::max(0.5f, 1.f + 2.f * cov * gauss());
    }
    if (local < k.prevLocal - 360.0) {
      // firing TDC
      k.Pc = k.Pivc * std::pow(vIvc / vTdc, kGamma);  // where compression ended
      k.open = false;
    }
    k.prevLocal = local;
    const float th = float(local);
    const VolumeSlope vs = cylinderVolumeSlope(e_, th);
    const float V = vs.v;
    const float lift = valveLift(th);

    if (lift <= 0.f && th < e_.valves.evoDeg) {
      // closed: compression is already in Pc; polytropic expansion + burn
      const float motored = k.Pc * std::pow(vTdc / V, kGamma);
      k.P = motored * (1.f + k.burnScale * burnt(k, th));
    } else if (lift > 0.f) {
      if (!k.open) {
        k.open = true;
        // the charge leaves for the exhaust: what burned, what did not, and how hot
        ExhaustCharge g;
        const float xb = k.fired ? wiebe(k.xp) : 0.f;
        const float burned = std::min(k.fuel, k.air / kAfr) * xb;
        g.fuel = k.fuel - burned;
        g.air = k.air - burned * kAfr;
        g.inert = burned * (1.f + kAfr);
        const float mass = k.air + k.fuel + k.residual / (1.f - k.residual) * k.air;
        const float Tevo = k.P * k.V / (std::max(mass, 1e-9f) * kR);
        g.T = Tevo * std::pow(std::min(1.f, kAtm / std::max(k.P, 1.f)), (kGamma - 1.f) / kGamma);
        g.flame = k.fired && xb > 0.02f && xb < 0.98f;
        after_.emit(c, g);
        if (c == 0) {
          if (evoLog_.size() == evoLog_.capacity()) evoLog_.erase(evoLog_.begin());
          evoLog_.push_back(k.P - kAtm);
        }
      }
      // piston motion (adiabatic), then exponential relaxation through the valve
      k.P *= std::pow(k.V / V, kGamma);
      const float area = std::min(float(M_PI) * dv_ * 0.25f * dv_ * lift * 2.f, portArea_);
      // Exact solution of cylinder + valve + header node over one step:
      // U = Geff·(Pg − pb), dPg/dt = −γP/V·U, pb = blocked-end pressure.
      const float pb = net.valveBlockedPressure(c);
      const float dP = std::fabs(k.P - kAtm - pb);
      // upstream density: hot cylinder gas on outflow, header gas on backflow
      const bool outflow = k.P - kAtm > pb;
      const float rho = outflow ? k.P / (287.f * 1100.f) : (kAtm + pb) / (287.f * 800.f);
      const float cd = outflow ? 0.7f : 0.45f;  // valves flow worse in reverse
      const float G = cd * area * std::sqrt(2.f / (rho * std::max(dP, 2000.f)));
      const float Yh = net.headerY(c);
      const float Geff = G * Yh / (G + Yh);
      const float gauge = k.P - kAtm;
      const float decay = std::exp(-kGamma * k.P * Geff * dt_ / V);
      k.P = kAtm + pb + (gauge - pb) * decay;
      k.Yv = G;
      // turbulent flow noise at the valve, scaled by dynamic pressure
      // through the valve only: a pop in the header adds flow at this node too
      const float vel = std::fabs(net.valveFlow(c) - net.valveExtFlow(c)) / std::max(area, 1e-6f);
      const float fc = std::min(500.f + 40.f * vel, 14000.f);
      const float a = std::exp(-2.f * float(M_PI) * fc / fs_);
      k.noiseLp = (1.f - a) * (2.f * uni() - 1.f) + a * k.noiseLp;
      const float noiseP = prm_.noise * 0.08f * rho * vel * vel * k.noiseLp * 3.f;
      net.setValve(c, G, gate() * (k.P - kAtm + noiseP));
    } else {
      // after EVC: the intake stroke eases the cylinder toward manifold pressure
      // (intake not modelled yet), then compression from IVC to firing TDC
      if (th < e_.valves.ivcDeg) {
        k.P += (trapped - k.P) * refill_;
        k.Pivc = k.P;
      } else {
        // compression; the burn starts before TDC (burnStart < 0)
        k.P = k.Pivc * std::pow(vIvc / V, kGamma) *
              (1.f + k.burnScale * burnt(k, th - 720.f));
      }
      net.setValve(c, 0.f, 0.f);
    }
    if (lift <= 0.f) net.setValve(c, 0.f, 0.f);
    k.V = V;
    {
      // torque on the crank: gas work P·dV per radian, and the inertia of the
      // reciprocating mass (x = V/A)
      const float dV = vs.dv, d2V = vs.d2v;
      const float w = s.crankOmega;
      crankTorque_ += (k.P - kAtm) * dV - recipMass_ * w * w * (dV / pistonArea_) * (d2V / pistonArea_);
    }
  }

  after_.step(net, gate());
}

void Combustion::post(const EngineState&, Network&) {}

}  // namespace es
