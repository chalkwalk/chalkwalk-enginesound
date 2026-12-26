#include <doctest/doctest.h>
#include "es/layers/Tyres.h"
#include "es/Synth.h"
#include <string>
#include <cmath>
#include <vector>

using namespace es;

namespace {
constexpr float FS = 48000.f;

std::vector<float> run(const TyreContact& t, float seconds, int wheel = 0) {
  Tyres ly(FS);
  EngineState s;
  s.tyres[wheel] = t;
  std::vector<float> out;
  Network none, *n = &none;  // (not used by the layer)
  for (int i = 0; i < int(seconds * FS); ++i) {
    ly.pre(s, *n);
    out.push_back(ly.pointOut(wheel));
  }
  return out;
}
double rms(const std::vector<float>& x, size_t from) {
  double e = 0;
  for (size_t i = from; i < x.size(); ++i) e += double(x[i]) * x[i];
  return std::sqrt(e / double(x.size() - from));
}
// energy in a band by direct DFT bins (coarse, 10 Hz)
double band(const std::vector<float>& x, float f0, float f1) {
  double e = 0;
  const size_t n = 24000, off = x.size() - n;
  for (float f = f0; f < f1; f += 10.f) {
    double re = 0, im = 0;
    for (size_t i = 0; i < n; ++i) {
      const double ph = 2 * M_PI * f * double(i) / FS;
      re += x[off + i] * std::cos(ph);
      im += x[off + i] * std::sin(ph);
    }
    e += re * re + im * im;
  }
  return e;
}
TyreContact squealing() {
  TyreContact t;
  t.slipAngle = 12.f * float(M_PI) / 180.f; t.slipSpeed = 5.f; t.load = 3500.f; t.rollSpeed = 25.f; t.surface = 0;
  return t;
}
}  // namespace

TEST_CASE("tyres_silent_when_gripping") {
  TyreContact t = squealing();
  t.slipAngle = 0.02f; t.slipSpeed = 0.5f;
  CHECK(rms(run(t, 0.5f), 4800) < 1e-3);
  CHECK(rms(run(TyreContact{}, 0.5f), 4800) < 1e-6);
}

TEST_CASE("tyre_squeal_level_and_pitch") {
  const auto x = run(squealing(), 1.5f);
  const double r = rms(x, 24000);
  const double line = band(x, 850, 1150), around = band(x, 1600, 1700) + band(x, 300, 400);
  MESSAGE("full squeal: " << r << " Pa rms at 1 m; 0.85-1.15 kHz over 300-400 + 1.6-1.7 kHz: " << 10 * std::log10(line / around) << " dB");
  CHECK(r > 0.7);
  CHECK(r < 1.4);
  CHECK(line > 3 * around);
}

TEST_CASE("squeal_sets_in_at_the_grip_peak") {
  TyreContact t = squealing();
  t.slipAngle = 7.f * float(M_PI) / 180.f;  // 0.82 of the peak: hard cornering, gripping
  const float below = Tyres::squealDrive(t);
  t.slipAngle = 11.f * float(M_PI) / 180.f;  // 1.3 of the peak
  const float past = Tyres::squealDrive(t);
  CHECK(below < 0.01f);
  CHECK(past > 0.5f);
}

TEST_CASE("no_scrub_while_the_tyre_grips") {
  // a fast corner within the grip: 5 degrees at 30 m/s slides the patch 2.6 m/s
  TyreContact t = squealing();
  t.slipRatio = 0.f;
  t.slipAngle = 5.f * float(M_PI) / 180.f;
  t.slipSpeed = 30.f * std::sin(t.slipAngle);
  CHECK(Tyres::scrubDrive(t) == 0.f);
  t.slipAngle = 20.f * float(M_PI) / 180.f;  // sliding
  t.slipSpeed = 30.f * std::sin(t.slipAngle);
  CHECK(Tyres::scrubDrive(t) > 0.3f);
}

TEST_CASE("gravel_crunches_without_squeal") {
  TyreContact t = squealing();
  t.surface = 3;
  t.slipSpeed = 10.f;  // a slide (`Rolling` has the rolling)
  CHECK(Tyres::squealDrive(t) == 0.f);
  const auto x = run(t, 1.f);
  CHECK(rms(x, 12000) > 0.2);
}

TEST_CASE("tyres_layer_registered") {
  CHECK(std::string(Synth::layerName(4)) == "tyres");
}

#include "es/PresetIO.h"
#include <fstream>
#include <sstream>

TEST_CASE("tyre_squeal_reaches_the_output") {
  auto rmsOut = [](bool squeal, int layer = 4) {
    std::ifstream f(std::string(ES_SOURCE_DIR) + "/presets/i4_na.json");
    std::stringstream ss; ss << f.rdbuf();
    auto cfg = std::make_shared<CarConfig>(*parseConfig(ss.str(), nullptr));
    Synth s(FS);
    s.requestConfig(cfg); s.pollConfig();
    LayerControl solo; solo.solo = true;
    s.setLayer(layer, solo);
    Controls c; c.external = true; c.externalRpm = 3000; c.throttle = 0.3f; c.gear = 3; c.externalSpeedMs = 25;
    if (squeal) for (auto& t : c.tyres) t = squealing();
    s.setControls(c);
    std::vector<float> L(256), R(256);
    double e = 0; int n = 0;
    for (int b = 0; b < 48000 / 256; ++b) {
      s.process(L.data(), R.data(), 256);
      if (b > 40) for (int i = 0; i < 256; ++i) { e += 0.5 * (L[i] * L[i] + R[i] * R[i]); ++n; }
    }
    return std::sqrt(e / n);
  };
  const double quiet = rmsOut(false), loud = rmsOut(true), engine = rmsOut(false, 0);
  MESSAGE("tyres solo at the listener: gripping " << quiet << ", squealing " << loud
          << "; exhaust at 3000 rpm, 30% throttle: " << engine << " (squeal " << 20 * std::log10(loud / engine) << " dB)");
  CHECK(loud > 100 * (quiet + 1e-9));
  CHECK(loud > 1e-3);
}
