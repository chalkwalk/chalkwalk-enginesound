#include <doctest/doctest.h>
#include "TestConfigs.h"
#include <cmath>

using namespace es;
static constexpr float FS = 48000.f;

static void run(Vehicle& v, float seconds, const Controls& c) {
  v.setControls(c);
  for (int i = 0; i < int(seconds * FS); ++i) v.step();
}

TEST_CASE("neutral_rev_rises_and_limits") {
  Vehicle v(test::i4(), test::hatch(), FS);
  v.reset(850, 0, true);
  Controls c; c.throttle = 1; c.gear = 0;
  v.setControls(c);
  float t = 0; bool reached = false;
  for (; t < 3.f; t += 1 / FS) if (v.step().rpm >= 7000 - 1) { reached = true; break; }
  CHECK(reached);
  int cuts = 0; bool last = false; float lo = 1e9f, hi = 0;
  for (int i = 0; i < int(2 * FS); ++i) {
    auto& s = v.step();
    lo = std::fmin(lo, s.rpm); hi = std::fmax(hi, s.rpm);
    if (s.fuelCut && !last) ++cuts;
    last = s.fuelCut;
  }
  CHECK(lo >= 7000 - 300); CHECK(hi <= 7000 + 50); CHECK(cuts >= 2);
}

TEST_CASE("idle_holds") {
  Vehicle v(test::i4(), test::hatch(), FS);
  v.reset(1500, 0, true);
  run(v, 5, Controls{});
  CHECK(std::fabs(v.state().rpm - 850) < 50);
}

TEST_CASE("engine_braking") {
  Vehicle v(test::i4(), test::hatch(), FS);
  auto car = test::hatch();
  float speed = 4000 * 2 * float(M_PI) / 60 / (car.gearRatios[2] * car.finalDrive) * car.wheelRadius;
  v.reset(4000, speed, true, 3);
  Controls c; c.gear = 3; c.throttle = 0;
  run(v, 0.3f, c);
  CHECK(v.state().torqueNm < 0);
  CHECK(v.state().rpm < 4000);
  CHECK(v.state().fuelCut);
}

TEST_CASE("clutch_dump_stalls_cleanly") {
  Vehicle v(test::i4(), test::hatch(), FS);
  v.reset(850, 0, true);
  Controls c; c.gear = 3; c.clutch = 0;
  run(v, 0.2f, c);
  c.clutch = 1;
  v.setControls(c);
  bool finite = true;
  for (int i = 0; i < int(2 * FS); ++i) {
    auto& s = v.step();
    finite = finite && std::isfinite(s.rpm) && std::isfinite(s.speedMs) && s.rpm >= 0;
  }
  CHECK(finite);
  CHECK(v.state().rpm == 0);
  CHECK_FALSE(v.state().running);
  // starter brings it back
  c.gear = 0; c.starter = true;
  run(v, 1.0f, c);
  c.starter = false;
  run(v, 2.0f, c);
  CHECK(v.state().running);
  CHECK(std::fabs(v.state().rpm - 850) < 100);
}

TEST_CASE("crank_angle_matches_rpm") {
  Vehicle v(test::i4(), test::hatch(), FS);
  Controls c; c.forced = true; c.forcedRpm = 3000; c.forcedLoad = 0.5f;
  v.reset(3000, 0, true);
  run(v, 0.5f, c);
  double a0 = v.state().crankDeg;
  v.step();
  double d = v.state().crankDeg - a0;
  if (d < 0) d += 720;
  CHECK(d == doctest::Approx(3000.0 * 6 / 48000).epsilon(1e-5));
}

// Follow mode (the race test bed's physics owns the crank speed).
TEST_CASE("follow_mode_tracks_rpm") {
  Vehicle v(test::i4(), test::hatch(), FS);
  Controls c; c.external = true; c.externalRpm = 3000; c.externalSpeedMs = 20; c.throttle = 1; c.gear = 2;
  run(v, 0.5f, c);
  c.externalRpm = 6000;
  run(v, 0.05f, c);
  CHECK(v.state().rpm == doctest::Approx(6000).epsilon(0.01));
  CHECK(v.state().load > 0.9f);
  CHECK(v.state().speedMs == doctest::Approx(20));
  CHECK(v.state().gear == 2);
}

TEST_CASE("follow_mode_runs_turbo") {
  TurboSpec t; t.fitted = true; t.compressorDiameter = 0.052f; t.turbineAR = 0.63f; t.wastegateBoostPa = 80000.f;
  Vehicle v(test::flat4(), test::hatch(), FS, t);
  Controls c; c.external = true; c.externalRpm = 5000; c.throttle = 1; c.gear = 3;
  run(v, 3.f, c);
  CHECK(v.state().boostPa > 0.8f * 80000.f);
}

TEST_CASE("follow_mode_is_told_of_the_limiter") {
  // the outside engine cuts the moment it is there, so its speed, seen 60 times a second, never shows it
  Vehicle v(test::i4(), test::hatch(), FS);
  Controls c; c.external = true; c.externalRpm = 0.99f * test::i4().redlineRpm; c.throttle = 1; c.gear = 2;
  run(v, 0.3f, c);
  CHECK_FALSE(v.state().fuelCut);
  c.externalLimiter = true;
  run(v, 0.02f, c);
  CHECK(v.state().fuelCut);
}

TEST_CASE("anti_lag_keeps_the_turbo_turning_with_the_foot_off") {
  TurboSpec t; t.fitted = true; t.compressorDiameter = 0.052f; t.turbineAR = 0.63f; t.wastegateBoostPa = 80000.f;
  auto boost = [&](bool fitted) {
    Vehicle v(test::flat4(), test::hatch(), FS, t);
    Controls c; c.external = true; c.externalAntiLag = fitted; c.externalRpm = 5000; c.throttle = 1; c.gear = 3;
    run(v, 3.f, c);
    c.throttle = 0;
    run(v, 0.6f, c);
    CHECK(v.state().torqueNm < 0.f);  // (it still slows the car)
    return v.state().boostPa;
  };
  const float with = boost(true), without = boost(false);
  MESSAGE("boost 0.6 s after the foot is off: " << with << " Pa with anti-lag, " << without << " without");
  CHECK(with > 0.4f * 80000.f);
  CHECK(without < 0.25f * 80000.f);
}

TEST_CASE("follow_mode_overrun_cuts_fuel") {
  Vehicle v(test::i4(), test::hatch(), FS);
  Controls c; c.external = true; c.externalRpm = 5000; c.throttle = 1; c.gear = 3;
  run(v, 0.5f, c);
  c.throttle = 0;
  run(v, 0.1f, c);
  CHECK(v.state().fuelCut);
}

// The manifold fills and empties at the rate the engine draws on it: the
// mean-value model's dp/dt = (RT/V)(m_throttle - m_cylinders) (Hendricks and
// Sorenson, SAE 900616) gives, with the throttle choked, a time constant
// tau = 120 V / (eta_v Vd rpm): longer at low speed and for a larger plenum.
TEST_CASE("manifold_fill_time_follows_plenum_volume_and_speed") {
  const EngineSpec e = test::i4();
  const float vd = es::displacement(e);
  auto rise = [&](float rpm, float vm) {
    EngineCore c(e);
    c.setManifoldVolume(vm);
    c.reset(0.3f * 101325.f);
    const float dt = 1e-4f;
    // idle air off (not running) so only the pedal moves the throttle
    for (int i = 0; i < 20000; ++i) c.step(dt, rpm, 0.f, 101325.f, false);  // settle closed
    const float p0 = c.manifoldPa();
    for (int i = 0; i < 40000; ++i) c.step(dt, rpm, 1.f, 101325.f, false);
    const float pEnd = c.manifoldPa();
    c.reset(p0);
    float p = p0, t = 0;
    for (; p < p0 + 0.632f * (pEnd - p0) && t < 4.f; t += dt) { c.step(dt, rpm, 1.f, 101325.f, false); p = c.manifoldPa(); }
    return t;
  };
  const float tau3000 = 120.f * 0.002f / (0.85f * vd * 3000.f);
  CHECK(rise(3000.f, 0.002f) == doctest::Approx(tau3000).epsilon(0.1));
  CHECK(rise(1000.f, 0.002f) == doctest::Approx(3.f * tau3000).epsilon(0.1));
  CHECK(rise(3000.f, 0.004f) == doctest::Approx(2.f * tau3000).epsilon(0.1));
}
