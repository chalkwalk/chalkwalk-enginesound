#include <doctest/doctest.h>
#include "es/PresetIO.h"
#include "es/Synth.h"
#include "es/layers/Gearbox.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

using namespace es;

namespace {
constexpr float kFs = 48000.f;
CarConfig preset(const std::string& n) {
  std::ifstream f(std::string(ES_SOURCE_DIR) + "/presets/" + n + ".json");
  std::stringstream t;
  t << f.rdbuf();
  std::string err;
  auto c = parseConfig(t.str(), &err);
  REQUIRE_MESSAGE(c.has_value(), err);
  return *c;
}
struct Box {
  CarConfig c;
  Gearbox g;
  EngineState s;
  Network net;
  explicit Box(const std::string& n) : c(preset(n)), g(c.engine, c.car, kFs) {}
  // in a gear at engine speed and torque
  void drive(int gear, float rpm, float torque) {
    s.running = true; s.gear = gear; s.torqueNm = torque; s.rpm = rpm; s.omega = s.crankOmega = rpm / 9.5493f;
    s.outputShaftOmega = gear > 0 ? s.omega / c.car.gearRatios[size_t(gear - 1)] : 0.f;
  }
  std::vector<float> run(float sec) {
    std::vector<float> x(size_t(sec * kFs));
    for (float& v : x) { g.pre(s, net); v = g.pointOut(0); }
    return x;
  }
};
float rms(const std::vector<float>& x, size_t from = 0) {
  double e = 0;
  for (size_t i = from; i < x.size(); ++i) e += double(x[i]) * x[i];
  return float(std::sqrt(e / double(x.size() - from)));
}
float db(float p) { return 20.f * std::log10(std::max(p, 1e-9f) / 2e-5f); }
float tone(const std::vector<float>& x, float hz) {  // amplitude at one frequency
  double c = 0, s = 0;
  for (size_t i = 0; i < x.size(); ++i) { const double a = 6.283185307 * hz * double(i) / kFs, w = 1 - std::cos(6.283185307 * double(i) / double(x.size())); c += x[i] * w * std::cos(a); s += x[i] * w * std::sin(a); }
  return float(2 * std::hypot(c, s) / double(x.size()));
}
}  // namespace

TEST_CASE("gear_noise_follows_the_worked_example_it_was_taken_from") {
  // Menkuc et al. 2021, table 1: 24/74 teeth of 3 mm module, 500 N·m at 4000 rpm of the pinion: 89.6 dB(A)
  const float v = 3.14159f * 0.072f * 4000.f / 60.f;
  CHECK(Gearbox::masudaDb(0.f, 74.f / 24.f, v, 500.f * 4000.f / 9.5493f) == doctest::Approx(89.6f).epsilon(0.008));
  // slanted teeth are quieter; twice the power is 6 dB
  CHECK(Gearbox::masudaDb(28.f, 3.f, v, 1e5f) < Gearbox::masudaDb(0.f, 3.f, v, 1e5f) - 4.f);
  CHECK(Gearbox::masudaDb(0.f, 3.f, v, 2e5f) == doctest::Approx(Gearbox::masudaDb(0.f, 3.f, v, 1e5f) + 6.02f));
}

TEST_CASE("teeth_give_the_ratio_and_share_no_divisor") {
  for (float r : {0.8f, 1.2f, 2.1f, 3.6f, 5.4f}) {
    const auto t = Gearbox::teeth(r, 56);
    CHECK(float(t.second) / float(t.first) == doctest::Approx(r).epsilon(0.02));
    CHECK(std::gcd(t.first, t.second) == 1);
  }
}

TEST_CASE("the_whine_is_at_teeth_times_shaft_speed_and_moves_with_the_gear") {
  Box b("i4_na");
  for (int gear : {2, 3}) {
    b.drive(gear, 4000.f, 120.f);
    b.run(0.2f);
    const auto x = b.run(0.5f);
    const float hz = 4000.f / 60.f * float(Gearbox::teeth(b.c.car.gearRatios[size_t(gear - 1)], 56).first);
    CHECK(tone(x, hz) > 5.f * tone(x, hz * 1.07f));
  }
}

TEST_CASE("a_race_box_whines_far_louder_than_a_road_cars_and_a_top_gear_straight_through_is_quiet") {
  Box road("i4_na"), race("formula_v10"), saloon("i6");
  road.drive(3, 6000.f, 150.f); race.drive(3, 15000.f, 330.f); saloon.drive(4, 5000.f, 250.f);
  road.run(0.2f); race.run(0.2f); saloon.run(0.2f);
  const float a = db(rms(road.run(0.3f))), b = db(rms(race.run(0.3f))), c = db(rms(saloon.run(0.3f)));
  saloon.drive(5, 5000.f, 250.f); saloon.run(0.5f);
  const float d = db(rms(saloon.run(0.3f)));
  MESSAGE("road " << a << ", race " << b << ", saloon 4th " << c << ", saloon 5th (direct) " << d);
  CHECK(b > a + 12.f);
  CHECK(d < c - 1.f);  // (the axle still sounds)
}

TEST_CASE("reverse_whines_though_the_forward_gears_hardly_do") {
  Box b("i4_na");
  b.drive(1, 2000.f, 60.f); b.run(0.2f);
  const float first = rms(b.run(0.3f));
  b.s.reverse = true; b.s.gear = 0; b.run(0.3f);
  CHECK(rms(b.run(0.3f)) > 1.5f * first);
}

TEST_CASE("lash_knocks_when_the_torque_turns_round_and_not_while_it_holds") {
  Box b("i4_na");
  b.drive(3, 2500.f, 100.f);
  b.run(0.5f);
  const float still = rms(b.run(0.1f));
  b.s.torqueNm = -30.f;
  const auto x = b.run(0.15f);
  float peak = 0;
  for (float v : x) peak = std::max(peak, std::fabs(v));
  MESSAGE("knock " << db(peak) << " dB peak over " << db(still));
  CHECK(peak > 3.f * still);
  b.run(0.5f);
  CHECK(rms(b.run(0.1f)) < 1.5f * still);
}

TEST_CASE("the_starter_is_heard_while_it_turns_the_engine_and_dies_away") {
  Box b("i4_na");
  b.s.starter = true; b.s.omega = b.s.crankOmega = 20.f;
  b.run(0.1f);
  const float on = rms(b.run(0.3f));
  CHECK(db(on) > 60.f);
  b.s.starter = false; b.s.running = true; b.s.omega = b.s.crankOmega = 90.f;
  b.run(1.5f);
  CHECK(rms(b.run(0.1f)) < 0.02f * on);
}

TEST_CASE("an_electric_car_has_no_such_box") {
  Box b("ev_dual_motor");
  b.s.gear = 1; b.s.torqueNm = 300.f; b.s.omega = 500.f;
  CHECK(rms(b.run(0.1f)) == 0.f);
  CHECK(std::string(Synth::layerName(11)) == "gearbox");
}
