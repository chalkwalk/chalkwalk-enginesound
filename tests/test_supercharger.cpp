// A Roots blower on the belt (EngineSpec::supercharger, DESIGN §6.16): what it does to the engine, and its whine.
#include "es/EngineCore.h"
#include "es/PresetIO.h"
#include "es/Synth.h"
#include <cmath>
#include <doctest/doctest.h>
#include <fstream>
#include <sstream>
#include <vector>
using namespace es;

namespace {
CarConfig v8(bool fitted) {
  std::stringstream ss;
  ss << std::ifstream(std::string(ES_SOURCE_DIR) + "/presets/v8_crossplane.json").rdbuf();
  auto c = parseConfig(ss.str(), nullptr);
  REQUIRE(c);
  c->engine.supercharger = {};
  if (fitted) { auto& s = c->engine.supercharger; s.fitted = true; s.displacement = 2.0e-3f; s.ratio = 2.2f; }
  return *c;
}
float torque(const EngineSpec& e, float rpm, float pedal) {
  EngineCore c(e);
  EngineCoreOut o;
  for (int i = 0; i < 2000; ++i) o = c.step(1e-3f, rpm, pedal, 101325.f, true);
  return o.torqueNm;
}
// the level at f (dB), a second of the engine held at rpm and a load, from the engine bay
std::vector<float> run(const CarConfig& c, float rpm, float throttle) {
  Synth s(48000.f, 1);
  s.setMasterGain(0.02f);  // (clear of the limiter)
  s.requestConfig(std::make_shared<CarConfig>(c));
  s.pollConfig();
  for (int i : {0, 1}) { LayerControl off; off.muted = true; s.setLayer(i, off); }  // (the intake and the blower alone)
  s.setListener(ListenerPos::EngineBay);
  Controls k; k.external = true; k.externalRpm = rpm; k.throttle = throttle; k.gear = 3;
  s.setControls(k);
  std::vector<float> L(48000 * 2), R = L;
  for (size_t i = 0; i < L.size(); i += 480) s.process(&L[i], &R[i], 480);
  return {L.begin() + 48000, L.end()};
}
float toneDb(const std::vector<float>& x, float f) {
  double a = 0, b = 0;
  for (size_t i = 0; i < x.size(); ++i) { const double w = 0.5 - 0.5 * std::cos(2 * M_PI * double(i) / double(x.size())), p = 2 * M_PI * f * double(i) / 48000.; a += w * x[i] * std::cos(p); b += w * x[i] * std::sin(p); }
  return float(10. * std::log10(a * a + b * b + 1e-12));
}
}  // namespace

TEST_CASE("a_blower_gives_torque_from_low_revs_and_takes_some_to_turn") {
  const EngineSpec with = v8(true).engine, without = v8(false).engine;
  CHECK(blown(without, 3000.f).fill == 1.f);
  const Blown b = blown(with, 4000.f);
  MESSAGE("at 4000 rpm: " << b.pressurePa / 1e5f << " bar, the charge " << b.fill << " times as dense");
  CHECK(b.pressurePa > 0.3e5f);
  CHECK(b.pressurePa < 1.2e5f);
  CHECK(1.f + b.pressurePa / 101325.f > b.fill);  // (hotter, so less is gained than the gauge says)
  const float low = torque(with, 2000.f, 1.f) / torque(without, 2000.f, 1.f), high = torque(with, 6000.f, 1.f) / torque(without, 6000.f, 1.f);
  MESSAGE("torque with it over without: " << low << " at 2000 rpm, " << high << " at 6000");
  CHECK(low > 1.15f);
  CHECK(low < b.fill * 1.1f);
  CHECK(torque(with, 5000.f, 0.f) < torque(without, 5000.f, 0.f));  // (and it drags a little with the foot off)
  CHECK(torque(with, 5000.f, 0.f) > 1.3f * torque(without, 5000.f, 0.f));
}

TEST_CASE("a_blower_whines_at_its_pockets_rate_and_louder_under_load") {
  const float rpm = 4000.f, hz = rpm / 60.f * 2.2f * 6.f;  // (three lobes, two rotors: six a turn)
  const auto with = run(v8(true), rpm, 1.f), without = run(v8(false), rpm, 1.f), light = run(v8(true), rpm, 0.15f);
  MESSAGE("at " << hz << " Hz: " << toneDb(with, hz) << " dB, without a blower " << toneDb(without, hz) << ", at light load " << toneDb(light, hz));
  CHECK(toneDb(with, hz) > toneDb(without, hz) + 10.f);
  CHECK(toneDb(with, hz) > toneDb(light, hz) + 3.f);
}

TEST_CASE("a_blower_round_trips_through_a_preset") {
  CarConfig c = v8(true);
  c.engine.supercharger.lobes = 4;
  const auto back = parseConfig(serializeConfig(c), nullptr);
  REQUIRE(back);
  CHECK(back->engine.supercharger.fitted);
  CHECK(back->engine.supercharger.lobes == 4);
  CHECK(back->engine.supercharger.displacement == doctest::Approx(2.0e-3f));
  CHECK(back->engine.supercharger.delivery == doctest::Approx(0.95f));
  CHECK_FALSE(parseConfig(serializeConfig(v8(false)), nullptr)->engine.supercharger.fitted);
}

TEST_CASE("the_two_blown_cars_hold_the_boost_their_blowers_were_measured_at") {
  struct { const char* car; float rpm, bar; } const at[] = {{"v6_60", 5600.f, 0.83f}, {"v8_crossplane", 6000.f, 0.43f}};
  for (const auto& a : at) {
    std::stringstream ss;
    ss << std::ifstream(std::string(ES_SOURCE_DIR) + "/presets/" + a.car + ".json").rdbuf();
    const auto c = parseConfig(ss.str(), nullptr);
    REQUIRE(c);
    REQUIRE(c->engine.supercharger.fitted);
    CAPTURE(a.car);
    CHECK(blown(c->engine, a.rpm).pressurePa / 1e5f == doctest::Approx(a.bar).epsilon(0.08));
    CHECK(c->engine.supercharger.ratio * c->engine.redlineRpm < 13000.f);
  }
}
