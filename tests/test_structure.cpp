#include <doctest/doctest.h>
#include "es/Fft.h"
#include "es/PresetIO.h"
#include "es/Synth.h"
#include "es/layers/Combustion.h"
#include "es/layers/Structure.h"
#include <cmath>
#include <fstream>
#include <sstream>
#include <vector>

using namespace es;

namespace {
constexpr float FS = 48000.f;

std::shared_ptr<CarConfig> preset(const char* name) {
  std::ifstream f(std::string(ES_SOURCE_DIR) + "/presets/" + name + ".json");
  std::stringstream ss; ss << f.rdbuf();
  return std::make_shared<CarConfig>(*parseConfig(ss.str(), nullptr));
}

double aWeight(double f) {
  const double g = f * f;
  return 1.2589 * 148693636.0 * g * g / ((g + 424.36) * std::sqrt((g + 11599.29) * (g + 544496.41)) * (g + 148693636.0));
}

// octaves from 31.5 Hz (dB re 20 uPa), then the whole in dB(A)
std::vector<double> octaves(std::vector<float> x) {
  const size_t n = x.size();
  std::vector<float> im(n, 0.f);
  fft(x.data(), im.data(), n);
  std::vector<double> e(11, 1e-30);
  for (size_t k = 1; k < n / 2; ++k) {
    const double f = double(k) * FS / double(n), p = 2.0 * (double(x[k]) * x[k] + double(im[k]) * im[k]) / double(n) / double(n) / 4e-10;
    const int b = int(std::floor(std::log2(f / 31.25) + 0.5));
    if (b >= 0 && b < 10) e[size_t(b)] += p;
    e[10] += p * aWeight(f) * aWeight(f);
  }
  for (double& v : e) v = 10 * std::log10(v);
  return e;
}

// at the driver's seat of a closed car at 80 km/h; solo: one layer, or -1 all
std::vector<double> seat(const char* name, int solo, float rpm, float throttle, int surface = 0, ListenerPos pos = ListenerPos::Cabin, float bushes = 1.f) {
  Synth s(FS);
  s.requestConfig(preset(name));
  s.pollConfig();
  s.setMasterGain(1e-3f);
  s.setListener(pos);
  s.setClosed(true);
  s.setMounts(1.f, bushes);
  LayerControl on; on.solo = true;
  if (solo >= 0) s.setLayer(solo, on);
  Controls c;
  c.external = true; c.externalRpm = rpm; c.gear = 3; c.externalSpeedMs = c.airSpeedMs = 80.f / 3.6f; c.throttle = throttle; c.externalTorqueNm = 200.f * throttle;
  for (auto& t : c.tyres) { t.load = 3500.f; t.rollSpeed = 80.f / 3.6f; t.surface = surface; }
  s.setControls(c);
  std::vector<float> L(1 << 16), R(1 << 16);
  s.process(L.data(), R.data(), int(L.size()));
  s.process(L.data(), R.data(), int(L.size()));
  for (float& v : L) v *= 1e3f;
  return octaves(L);
}
}  // namespace

// The textbook unbalanced forces: a four's second order, 4 m r w^2 r/l; none of either order in a V12
TEST_CASE("a_four_shakes_at_twice_its_speed_and_a_v12_does_not") {
  auto shake = [](const char* name) {
    auto cfg = preset(name);
    auto net = Network::build(cfg->engine, cfg->exhaust, FS, 2);
    Combustion ly(cfg->engine, FS, cfg->combustion, cfg->exhaust);
    EngineState s;
    s.rpm = 3000.f; s.omega = s.crankOmega = 3000.f / 9.5493f; s.load = 0.5f; s.running = true;
    double c = 0, d = 0, one = 0, oned = 0;
    const int n = 1920;  // two turns
    for (int i = 0; i < n; ++i) {
      const double a = 2 * M_PI * 2 * i / n;
      s.crankDeg = 720.0 * i / n;
      ly.pre(s, *net);
      const double f = std::hypot(ly.shakeUp(), 0.f) * (ly.shakeUp() < 0 ? -1 : 1) + ly.shakeSide();
      c += f * std::cos(2 * a) * 2 / n; d += f * std::sin(2 * a) * 2 / n;
      one += f * std::cos(a) * 2 / n; oned += f * std::sin(a) * 2 / n;
    }
    return std::pair<double, double>(std::hypot(one, oned), std::hypot(c, d));
  };
  auto e = preset("i4_na")->engine;
  const double r = e.stroke / 2, w = 3000 / 9.5493, m = 0.63 * std::pow(e.bore / 0.086, 3);
  const double want = 4 * m * r * w * w * r / e.conRod;
  const auto i4 = shake("i4_na"), v12 = shake("v12"), v8 = shake("v8_crossplane");
  MESSAGE("i4 at 3000 rpm: first order " << i4.first << " N, second " << i4.second << " N (textbook " << want << "); V12 second " << v12.second << ", cross-plane V8 " << v8.second);
  CHECK(std::fabs(i4.second / want - 1) < 0.05);
  CHECK(i4.first < 0.02 * want);
  CHECK(v12.second < 0.02 * want);
  CHECK(v8.second < 0.02 * want);
}

TEST_CASE("the_roads_sound_through_the_structure_is_as_measured") {
  Structure ly(EngineSpec{}, FS, nullptr);
  Network none, *net = &none;  // (not used by the layer)
  EngineState s;
  for (TyreContact& t : s.tyres) { t.rollSpeed = 80.f / 3.6f; t.load = 3500.f; }
  std::vector<float> x(1 << 17);
  for (int i = 0; i < 24000; ++i) ly.pre(s, *net);
  for (float& v : x) { ly.pre(s, *net); v = ly.atEar(); }
  const auto e = octaves(x);
  // the paper's octaves for two wheels; four here, on tarmac 9 dB smoother than its rollers
  const double want[4] = {62 + 3 - 9, 66 + 3 - 9, 69 + 3 - 9, 55 + 3 - 9};
  for (int b = 0; b < 4; ++b) { CAPTURE(b); MESSAGE((31.5 * (1 << b)) << " Hz: " << e[size_t(b)] << " dB, wanted " << want[b]); CHECK(std::fabs(e[size_t(b)] - want[b]) < 3.0); }
  for (TyreContact& t : s.tyres) t.load = 0;  // in the air
  for (int i = 0; i < 48000; ++i) ly.pre(s, *net);
  for (float& v : x) { ly.pre(s, *net); v = ly.atEar(); }
  CHECK(octaves(x)[1] < 0);
}

// In real cars the structure leads below about 200 Hz and the air above it
TEST_CASE("structure_leads_the_lows_in_the_cabin") {
  const auto air = seat("i4_na", 7, 2500.f, 0.3f), body = seat("i4_na", 8, 2500.f, 0.3f);
  for (size_t b = 0; b < 6; ++b) MESSAGE((31.5 * (1 << b)) << " Hz: rolling through the air " << air[b] << ", structure " << body[b] << " dB");
  CHECK(body[0] > air[0]); CHECK(body[1] > air[1]);
  CHECK(air[4] > body[4]); CHECK(air[5] > body[5] + 10);
  // (the V12: a smooth engine, so what is left is the road)
  const auto road = seat("v12", 8, 4000.f, 0.3f);
  CHECK(seat("v12", 8, 4000.f, 0.3f, 3)[1] > road[1] + 6);                                   // gravel rumbles
  CHECK(seat("v12", 8, 4000.f, 0.3f, 0, ListenerPos::Cabin, 2.f)[1] > road[1] + 4);         // stiffer bushes pass more
  CHECK(seat("i4_na", 8, 2500.f, 0.3f, 0, ListenerPos::ExteriorRear)[10] < 0);                // nobody outside hears it
}

// Closed cars measured at 130 km/h: 62-77 dB(A) (Auto Swiat, 2010, the best and worst of its tests); at 70 mph
// 64-68 (Car and Driver); a saloon at 100 km/h, 66 (Archives of Acoustics 44(2), 2019)
TEST_CASE("a_closed_car_cruises_as_loud_as_real_ones") {
  auto cruise = [](float kmh) {
    Synth s(FS);
    s.requestConfig(preset("i6"));
    s.pollConfig();
    s.setMasterGain(1e-3f);
    s.setListener(ListenerPos::Cabin);
    s.setClosed(true);
    Controls c;
    c.external = true; c.externalRpm = 23.f * kmh; c.gear = 6; c.externalSpeedMs = c.airSpeedMs = kmh / 3.6f; c.dragArea = 0.65f;
    c.throttle = 0.15f; c.externalTorqueNm = 60.f;
    for (auto& t : c.tyres) { t.load = 3500.f; t.rollSpeed = kmh / 3.6f; }
    s.setControls(c);
    std::vector<float> L(1 << 16), R(1 << 16);
    s.process(L.data(), R.data(), int(L.size()));
    s.process(L.data(), R.data(), int(L.size()));
    for (float& v : L) v *= 1e3f;
    return octaves(L)[10];
  };
  const double a = cruise(100.f), b = cruise(113.f), c = cruise(130.f);
  MESSAGE("a straight-six at a cruise: " << a << " dB(A) at 100 km/h, " << b << " at 113, " << c << " at 130");
  CHECK(std::fabs(a - 66) < 2.5);
  CHECK(b > 64); CHECK(b < 70);
  CHECK(c > 67); CHECK(c < 73);
}

TEST_CASE("structure_layer_registered") { CHECK(std::string(Synth::layerName(8)) == "structure"); }
