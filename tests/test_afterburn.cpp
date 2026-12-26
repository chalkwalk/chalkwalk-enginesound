#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/EngineCore.h"
#include "es/Network.h"
#include "es/PresetIO.h"
#include "es/layers/Combustion.h"
#include <cmath>

using namespace es;
static constexpr float FS = 48000.f;

// Afterfire (DESIGN §6.1.1): fuel reaches the exhaust according to the engine's
// fuel system and control, and lights where the physics allows.

TEST_CASE("pop_volume_is_constant_pressure_heating") {
  // dV = (γ−1)/γ · Q/p: 1 kJ at 1 atm, γ = 1.3, adds 2.28 litres
  CHECK(Afterburn::popVolume(1000.f) == doctest::Approx(0.3f / 1.3f * 1000.f / 101325.f));
}

TEST_CASE("flammability_needs_fuel_and_oxygen_together") {
  ExhaustCharge stoich{1e-3f, 14.7e-3f, 0.f, 400.f, false};
  CHECK(Afterburn::flammable(stoich));
  // the 0.7 % a complete burn leaves, in its burned gas: stoichiometric between
  // its own fuel and air, but far too dilute to carry a flame
  ExhaustCharge trace{0.007e-3f, 0.103e-3f, 15.6e-3f, 900.f, false};
  CHECK_FALSE(Afterburn::flammable(trace));
  // a lean mixture that will not burn cold burns hot (limits widen with T)
  ExhaustCharge lean{1e-3f, 14.7e-3f / 0.55f, 0.f, 300.f, false};
  CHECK_FALSE(Afterburn::flammable(lean));
  lean.T = 900.f;
  CHECK(Afterburn::flammable(lean));
  CHECK(Afterburn::ignitionDelay(1200.f) == doctest::Approx(1e-3f));
  CHECK(Afterburn::ignitionDelay(900.f) > 100.f * Afterburn::ignitionDelay(1200.f));
}

TEST_CASE("fuel_system_decides_the_cuts") {
  FuelSpec port, carb, pops, race;
  carb.system = FuelSystem::Carburettor;
  pops.overrunRetardDeg = 50.f;
  race.limiter = CutMode::Spark;
  CHECK(fuelDecision(port, true, false, true).fuelCut);
  CHECK_FALSE(fuelDecision(carb, true, false, true).fuelCut);  // a carburettor cannot cut
  const FuelDecision p = fuelDecision(pops, true, false, true);
  CHECK_FALSE(p.fuelCut);
  CHECK(p.retardDeg == 50.f);
  CHECK(fuelDecision(port, false, true, true).fuelCut);
  CHECK(fuelDecision(race, false, true, true).sparkCut);
  CHECK(fuelDecision(carb, false, true, true).sparkCut);  // nor can its limiter
  CHECK(fuelDecision(carb, false, false, false).fuelCut);  // stopped
}

TEST_CASE("a_change_up_cuts_each_engine_its_own_way") {
  FuelSpec port, carb, pops, race;
  carb.system = FuelSystem::Carburettor;
  pops.overrunRetardDeg = 50.f;
  race.limiter = CutMode::Spark;
  CHECK(fuelDecision(port, false, false, true, true).fuelCut);
  CHECK(fuelDecision(carb, false, false, true, true).sparkCut);
  const FuelDecision bark = fuelDecision(pops, false, false, true, true), bang = fuelDecision(race, false, false, true, true);
  CHECK_FALSE(bark.fuelCut);
  CHECK_FALSE(bark.sparkCut);
  CHECK(bark.retardDeg == 50.f);
  CHECK(bang.sparkCut);
  CHECK(bang.cutShare < 1.f);
  CHECK(bang.retardDeg > 0.f);
}

TEST_CASE("a_cut_bangs_only_if_some_cylinders_still_fire_late") {
  // what the cut ones leave lights on the gas of those fired late, where the headers meet
  auto pops = [](float share, float retard) {
    const EngineSpec e = test::i4();
    const ExhaustSpec x = test::exhaustI4();
    auto net = Network::build(e, x, FS, 2);
    Combustion comb(e, FS, {}, x);
    comb.afterburn().setWallK(900.f);
    EngineState s;
    s.rpm = 6500.f; s.omega = s.crankOmega = s.rpm / 9.5493f; s.load = s.throttle = 1.f; s.running = true;
    int before = 0;
    for (int i = 0; i < int(2 * FS); ++i) {
      if (i == int(FS)) { before = comb.afterburn().stats().pops; s.sparkCut = true; s.cutShare = share; s.retardDeg = retard; }
      s.crankDeg = std::fmod(s.crankDeg + 6. * s.rpm / FS, 720.);
      comb.pre(s, *net); net->tick(); comb.post(s, *net);
    }
    return comb.afterburn().stats().pops - before;
  };
  const int all = pops(1.f, 0.f), some = pops(0.6f, 50.f);
  MESSAGE("bangs in a second: every spark cut " << all << ", three in five " << some);
  CHECK(all == 0);
  CHECK(some > 20);
}

TEST_CASE("traction_control_leaves_out_its_share_of_the_cycles") {
  // an injected engine gets no fuel for them, a racing one no spark
  auto run = [](CutMode mode, float share) {
    EngineSpec e = test::i4();
    e.fuel.limiter = mode;
    const ExhaustSpec x = test::exhaustI4();
    auto net = Network::build(e, x, FS, 2);
    Combustion comb(e, FS, {}, x);
    EngineState s;
    s.rpm = 6000.f; s.omega = s.crankOmega = s.rpm / 9.5493f; s.load = s.throttle = 1.f; s.running = true;
    s.leftOut = share;
    for (int i = 0; i < int(2 * FS); ++i) {
      s.crankDeg = std::fmod(s.crankDeg + 6. * s.rpm / FS, 720.);
      comb.pre(s, *net); net->tick(); comb.post(s, *net);
    }
    return comb.cycles();
  };
  const auto road = run(CutMode::Fuel, 0.4f), race = run(CutMode::Spark, 0.4f), none = run(CutMode::Fuel, 0.f);
  const auto share = [](long n, const Combustion::CycleCounts& c) { return double(n) / double(c.fired + c.lean + c.rich + c.diluted + c.spark + c.noFuel + c.hurt); };
  CHECK(share(road.noFuel + road.lean, road) == doctest::Approx(0.4).epsilon(0.2));  // (the film on the port's walls still gives them a little)
  CHECK(road.spark == 0);
  CHECK(share(race.spark, race) == doctest::Approx(0.4).epsilon(0.2));
  CHECK(none.spark + none.noFuel == 0);
}

TEST_CASE("fuel_spec_round_trips_through_a_preset") {
  CarConfig c;
  c.engine = test::i4();
  c.exhaust = test::exhaustI4();
  c.engine.fuel.system = FuelSystem::Carburettor;
  c.engine.fuel.limiter = CutMode::Spark;
  c.engine.fuel.overrunRetardDeg = 12.f;
  c.engine.fuel.heldShift = true;
  c.engine.fuel.source = "test";
  std::string err;
  const auto parsed = parseConfig(serializeConfig(c), &err);
  REQUIRE(parsed.has_value());
  const CarConfig& back = *parsed;
  CHECK(back.engine.fuel.system == FuelSystem::Carburettor);
  CHECK(back.engine.fuel.limiter == CutMode::Spark);
  CHECK(back.engine.fuel.overrunRetardDeg == 12.f);
  CHECK(back.engine.fuel.heldShift);
  CHECK(back.engine.fuel.source == "test");
}

namespace {
struct LiftResult { AfterburnStats st; Combustion::CycleCounts cycles; };
// 2 s at 6000 rpm, full load, then 2 s closed at 5000 rpm (overrun)
LiftResult liftOff(FuelSpec f, bool cat, float wallK) {
  EngineSpec e = test::i4();
  e.fuel = f;
  ExhaustSpec x = test::exhaustI4();
  x.cat = cat;
  Vehicle v(e, test::hatch(), FS);
  v.reset(6000, 0, true);
  auto net = Network::build(e, x, FS, 2);
  Combustion comb(e, FS, {}, x);
  comb.afterburn().setWallK(wallK);
  Controls c; c.forced = true;
  AfterburnStats before;
  for (int i = 0; i < int(4 * FS); ++i) {
    const bool lift = i > int(2 * FS);
    if (i == int(2 * FS)) before = comb.afterburn().stats();
    c.forcedRpm = lift ? 5000.f : 6000.f; c.forcedLoad = lift ? 0.f : 1.f;
    v.setControls(c);
    auto& s = v.step();
    comb.pre(s, *net); net->tick(); comb.post(s, *net);
  }
  LiftResult r{comb.afterburn().stats(), comb.cycles()};
  CHECK(before.pops == 0);  // steady full load: the burn is complete, nothing to light
  return r;
}
}  // namespace

TEST_CASE("stock_injection_lifts_off_without_pops") {
  // fuel cut on overrun: the cylinders pump dry air
  const LiftResult r = liftOff(FuelSpec{}, false, 900.f);
  MESSAGE("port injection, fuel cut: " << r.st.pops << " pops");
  CHECK(r.st.pops == 0);
}

TEST_CASE("carburettor_pops_on_a_hot_lift_off") {
  // the wall film built at full load floods the overrun charge past the rich
  // limit: the cylinders misfire and the charge lights in the hot exhaust
  FuelSpec carb; carb.system = FuelSystem::Carburettor;
  const LiftResult hot = liftOff(carb, false, 900.f), cold = liftOff(carb, false, 350.f);
  MESSAGE("carburettor: rich misfires " << hot.cycles.rich << ", pops hot " << hot.st.pops << " ("
          << hot.st.heatJ << " J), cold " << cold.st.pops << " (" << cold.st.heatJ << " J)");
  CHECK(hot.cycles.rich > 10);
  CHECK(hot.st.pops > 10);
  CHECK(hot.st.heatJ > 5.0 * cold.st.heatJ);  // a cold exhaust barely lights it
}

TEST_CASE("pops_map_crackles_in_the_headers") {
  // fuel kept on and the spark retarded: burns still alight at EVO
  FuelSpec pops; pops.overrunRetardDeg = 50.f;
  const LiftResult r = liftOff(pops, false, 900.f);
  MESSAGE("pops map: " << r.st.pops << " pops, " << r.st.byZone[0] << " in the headers");
  CHECK(r.st.pops > 10);
  CHECK(r.st.byZone[0] > r.st.pops / 2);
}

TEST_CASE("catalyst_takes_fuel_before_the_muffler") {
  FuelSpec carb; carb.system = FuelSystem::Carburettor;
  const LiftResult open = liftOff(carb, false, 900.f), cat = liftOff(carb, true, 900.f);
  const int downOpen = open.st.byZone[2] + open.st.byZone[3], downCat = cat.st.byZone[2] + cat.st.byZone[3];
  MESSAGE("carburettor, downstream pops: no cat " << downOpen << ", cat " << downCat << " (cat oxidised "
          << cat.st.catJ << " J)");
  CHECK(cat.st.catJ > 0.0);
  CHECK(downCat < downOpen);
}
