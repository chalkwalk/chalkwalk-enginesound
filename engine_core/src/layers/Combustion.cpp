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
constexpr float kSeatOut = 0.034f;  // see Combustion::lift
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
// Compressible flow through an orifice (Heywood, appendix C): mass flow = Cd·A·p0/sqrt(R·T0)·ψ(p/p0), with
// ψ constant once the throat is sonic (p/p0 below 0.546 at γ = 1.3)
float orificePsi(float x) {
  constexpr float crit = 0.5457f;
  x = std::clamp(x, crit, 1.f);
  const float a = std::pow(x, 1.f / kGamma);
  return a * std::sqrt(std::max(2.f * kGamma / (kGamma - 1.f) * (1.f - x / a), 0.f));
}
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
  for (auto& c : cyl_) c.film = -1.f;
  ill_.assign(size_t(e.cylinders), 0);
  {
    int at = 0;
    for (int b = 0; b < 2; ++b)
      for (int c = 0; c < e.cylinders; ++c)
        if ((c < int(e.bank.size()) ? e.bank[size_t(c)] : 0) == b) ill_[size_t(c)] = at++;
  }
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
  const float dvIn = 0.36f * e.bore;                      // inlet valve head, as in Intake
  inletArea_ = 2.f * float(M_PI) * 0.25f * dvIn * dvIn;
  const float out = kSeatOut * (e.valves.evcDeg - e.valves.evoDeg);
  evo_ = e.valves.evoDeg - out;
  evc_ = e.valves.evcDeg + out;
  evoLog_.reserve(1024);
  refill_ = 1.f - std::exp(-dt_ / 0.003f);
  flowAlpha_ = 1.f - std::exp(-dt_ / 0.05f);
  // reciprocating mass per cylinder: piston, pin and rings (~0.42 kg) and a
  // third of the rod (~0.2 kg) for a typical 86 mm road engine, scaled with bore³
  recipMass_ = 0.63f * std::pow(e.bore / 0.086f, 3.f);
  pistonArea_ = 0.25f * float(M_PI) * e.bore * e.bore;
  for (int c = 0; c < e.cylinders; ++c) {
    const float a = boreAxisDeg(e, c) * float(M_PI) / 180.f;
    axisUp_.push_back(std::cos(a)); axisSide_.push_back(std::sin(a));
  }
}

float Combustion::uni() { return float(rng_()) / float(rng_.max()); }
float Combustion::gauss() {
  float u1 = std::max(uni(), 1e-7f), u2 = uni();
  return std::sqrt(-2.f * std::log(u1)) * std::cos(2.f * float(M_PI) * u2);
}

float Combustion::lift(float local, float opens, float closes) {
  const float out = kSeatOut * (closes - opens), a = opens - out, b = closes + out;
  if (local <= a || local >= b) return 0.f;
  return std::pow(std::sin(float(M_PI) * (local - a) / (b - a)), 1.7f);
}

void Combustion::pre(const EngineState& s, Network& net) {
  const float load = std::max(s.load, 0.f);
  const float trapped = manifoldPressure(load);
  const float cov = prm_.covIdle + (prm_.covLoad - prm_.covIdle) * std::min(load, 1.f);
  // the cylinder reaches the manifold's pressure by the time its inlet valve closes, at any
  // speed (`trapped` is the charge at IVC): within 3 ms, or a sixth of the stroke if shorter
  const float refill = std::max(refill_, 1.f - std::exp(-6.f * 6.f * s.rpm * dt_ / std::max(e_.valves.ivcDeg - evc_, 60.f)));
  const float vTdc = cylinderVolume(e_, 0.f);
  const float vIvc = cylinderVolume(e_, e_.valves.ivcDeg);

  // the burn's progress, one sample on at angle a (deg after firing TDC), and the heat it
  // has given. Heat released at volume V raises the pressure by (γ−1)·dQ/V, which then falls
  // as V^−γ: later on it is worth V^(γ−1), so a late burn, which has done less work, leaves
  // the gas hotter. Counted against the MBT burn at the same progress.
  const float degPerSample = 6.f * s.rpm * dt_;
  auto burnt = [&](Cyl& k, float a) {
    if (a >= k.burnStart && k.xp < 1.f) {
      const float late = cylinderVolume(e_, a) / cylinderVolume(e_, k.mbtStart + k.xp * k.burnDeg);
      const float before = wiebe(k.xp);
      k.xp += degPerSample / k.burnDeg * std::pow(late, -kExpansionExp);
      k.heat += (wiebe(k.xp) - before) * std::pow(late, kGamma - 1.f);
    }
    return k.heat;
  };

  crankTorque_ = shakeUp_ = shakeSide_ = 0;
  float kgS = 0.f;  // out through the exhaust valves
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
      // traction control leaves out whole cycles, here and there (drawn only while it does)
      const bool left = s.leftOut > 0.f && uni() < s.leftOut, bySpark = e_.fuel.system == FuelSystem::Carburettor || e_.fuel.limiter == CutMode::Spark;
      const float metered = (s.fuelCut || !s.running || (left && !bySpark)) ? 0.f : phiMeter * k.air / kAfr;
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
      bool hurt = false;
      if (s.whole < 1.f) {
        const float lost = (1.f - std::max(s.whole, 0.f)) * float(e_.cylinders);  // cylinders' worth
        const int ill = int(std::ceil(lost));
        hurt = ill_[size_t(c)] < ill && uni() * float(ill) < lost;
      }
      const bool cut = (left && bySpark) || (s.sparkCut && (s.cutShare >= 1.f || uni() < s.cutShare));
      k.fired = !hurt && s.running && !cut && k.fuel > 0.f && phi >= Afterburn::leanLimit(kChargeK) &&
                phi <= kRichMisfire && !diluted;
      if (k.fired) ++counts_.fired;
      else if (hurt) ++counts_.hurt;
      else if (k.fuel <= 0.f || !s.running) ++counts_.noFuel;
      else if (cut) ++counts_.spark;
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
      k.xp = k.heat = 0.f;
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
    if (k.V <= 0.f) {
      // the first sample may fall anywhere in the cycle: start from gas at rest there
      k.V = V;
      k.mass = k.P * V / (kR * net.headerK());
    }
    const float lift = Combustion::lift(th, e_.valves.evoDeg, e_.valves.evcDeg);

    if (lift <= 0.f && th < evo_) {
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
        if (mass > 0.f) k.mass = mass;  // (none yet if started mid-stroke)
        const float Tevo = k.P * k.V / (k.mass * kR);
        // Gas keeps its enthalpy through the valve (the jet's speed is lost to heat in the port). The first out
        // is as hot as the cylinder was. By the first law, blowing down at one volume from T1 to T2, with the
        // share x of the charge left behind, and pushing that out at one pressure, the mean of it all is
        // T1/γ + x·T2·(1 − 1/γ), where x·T2 = T1·(p2/p1).
        const float pr = std::min(1.f, kAtm / std::max(k.P, 1.f));
        g.front = Tevo;
        g.T = Tevo * (1.f / kGamma + pr * (1.f - 1.f / kGamma));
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
      // hot cylinder gas on outflow, header gas on backflow
      const bool outflow = k.P - kAtm > pb;
      // the gas flowing: the cylinder's own (its temperature from what is left in it) or the header's
      const float Tup = outflow ? std::clamp(k.P * V / (k.mass * kR), 250.f, 2800.f) : net.headerK();
      const float rho = (outflow ? k.P : kAtm + pb) / (kR * Tup);
      const float cd = outflow ? 0.7f : 0.45f;  // valves flow worse in reverse
      // The gas expands from the cylinder's pressure to the header's on its way through, so the
      // header takes more volume than the cylinder gives, by the ratio of the pressures (the
      // stagnation temperature is kept: the jet's speed is lost in the port). U = G·(P − p),
      // G from the pressures as they stand (at least 2 kPa apart: the flow's square root).
      const float ph = std::max(kAtm + net.valvePressure(c), 0.2f * kAtm);
      const float hi = std::max(std::max(k.P, ph), std::min(k.P, ph) + 2000.f), lo = std::min(k.P, ph);
      const float massRt = cd * area * hi * std::sqrt(kR * Tup) * orificePsi(lo / hi);  // ṁRT
      const float G = massRt / ph / (hi - lo);
      const float Yh = net.headerY(c);
      const float Geff = G * Yh / (G + Yh);
      const float gauge = k.P - kAtm;
      // while both valves are open the cylinder also breathes with the inlet manifold
      const float liftIn = Combustion::lift(th, e_.valves.ivoDeg, e_.valves.ivcDeg);
      float Kin = 0.f;  // p·G of that path
      if (liftIn > 0.f) {
        const float up = std::max(std::max(k.P, trapped), std::min(k.P, trapped) + 2000.f), dn = std::min(k.P, trapped);
        const float Tin = k.P > trapped ? std::clamp(k.P * V / (k.mass * kR), 250.f, 2800.f) : kChargeK;
        const float mrt = 0.6f * inletArea_ * liftIn * up * std::sqrt(kR * Tin) * orificePsi(dn / up);
        Kin = mrt / (up - dn);
        k.mass = std::max(k.mass - mrt / (up - dn) * (k.P - trapped) / (kR * Tin) * dt_, 1e-7f);
      }
      const float Kex = ph * Geff;
      const float rest = (Kex * pb + Kin * (trapped - kAtm)) / std::max(Kex + Kin, 1e-12f);  // gauge
      k.P = kAtm + rest + (gauge - rest) * std::exp(-kGamma * (Kex + Kin) * dt_ / V);
      k.Yv = G;
      const float out = (net.valveFlow(c) - net.valveExtFlow(c)) * ph / (kR * Tup);
      kgS += out;
      k.mass = std::max(k.mass - out * dt_, 1e-7f);
      // turbulent flow noise at the valve, scaled by dynamic pressure
      // through the valve only: a pop in the header adds flow at this node too
      // (as fast as the upstream gas goes in, before it expands, and no faster than sound: sqrt(2γRT/(γ+1)))
      const float vel = std::min(std::fabs(net.valveFlow(c) - net.valveExtFlow(c)) * ph / hi / std::max(area, 1e-6f), 600.f);
      const float fc = std::min(500.f + 40.f * vel, 14000.f);
      const float a = std::exp(-2.f * float(M_PI) * fc / fs_);
      k.noiseLp = (1.f - a) * (2.f * uni() - 1.f) + a * k.noiseLp;
      const float noiseP = prm_.noise * 0.08f * rho * vel * vel * k.noiseLp * 3.f;
      net.setValve(c, G, gate() * (k.P - kAtm + noiseP));
    } else {
      // after EVC: the intake stroke eases the cylinder toward manifold pressure
      // (intake not modelled yet), then compression from IVC to firing TDC
      if (th < e_.valves.ivcDeg) {
        k.P += (trapped - k.P) * refill;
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
      const float push = recipMass_ * w * w * d2V / pistonArea_;
      shakeUp_ += push * axisUp_[c]; shakeSide_ += push * axisSide_[c];
    }
  }

  exhaustKgS_ += flowAlpha_ * (kgS - exhaustKgS_);
  net.setMeanFlow(std::max(exhaustKgS_, 0.f), gate() * prm_.noise);
  after_.step(net, gate());
}

void Combustion::post(const EngineState&, Network&) {}

}  // namespace es
