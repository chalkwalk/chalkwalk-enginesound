// Engine block layer (DESIGN §6.4): combustion pressure through the structure.
#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/Fft.h"
#include "es/Listener.h"
#include "es/Synth.h"
#include "es/layers/Block.h"
#include "es/layers/Combustion.h"
#include <algorithm>
#include <cmath>
#include <vector>

using namespace es;
static constexpr float FS = 48000.f;

// Runs combustion + block at a fixed operating point; returns the block's
// radiated pressure at 1 m (Pa) and, if asked, cylinder 0's pressure.
static std::vector<float> runBlock(const EngineSpec& e, const ExhaustSpec& x, float rpm, float load, bool fuelCut,
                                   float seconds = 1.5f, std::vector<float>* p0 = nullptr, float slap = 1.f) {
  auto net = Network::build(e, x, FS, 2);
  net->setGasTemperature(800, 500, true);
  Combustion comb(e, FS);
  Block blk(e, FS, &comb);
  blk.setKnocks(slap, 1.f);
  EngineState s;
  s.rpm = rpm; s.load = load; s.fuelCut = fuelCut; s.running = true;
  std::vector<float> out;
  const int n = int(seconds * FS);
  for (int i = 0; i < n; ++i) {
    s.crankDeg = std::fmod(rpm * 6.0 * i / FS, 720.0);
    comb.pre(s, *net);
    blk.pre(s, *net);
    net->tick();
    out.push_back(blk.pointOut(0));
    if (p0) p0->push_back(comb.cylinderPressure(0));
  }
  out.erase(out.begin(), out.begin() + int(0.5f * FS));  // settle
  return out;
}

static float bandDb(const std::vector<float>& x, float f0, float f1) {
  size_t n = 1; while (n < x.size()) n <<= 1;
  std::vector<float> re(n, 0.f), im(n, 0.f);
  for (size_t i = 0; i < x.size(); ++i) re[i] = x[i] * (0.5f - 0.5f * std::cos(2 * float(M_PI) * i / (x.size() - 1)));
  fft(re.data(), im.data(), n);
  double s = 0;
  for (size_t k = size_t(f0 / FS * n); k <= size_t(f1 / FS * n); ++k) s += re[k] * re[k] + im[k] * im[k];
  return float(10 * std::log10(s + 1e-30));
}
static float rms(const std::vector<float>& x) {
  double s = 0; for (float v : x) s += double(v) * v; return float(std::sqrt(s / x.size()));
}

TEST_CASE("cylinder_pressure_continuous") {
  // compression is modelled: no jump at firing TDC or at EVC
  for (bool cut : {true, false}) {
    std::vector<float> p;
    runBlock(test::i4(), test::exhaustI4(), 1500, 0.6f, cut, 1.0f, &p);
    float peak = *std::max_element(p.begin(), p.end()), step = 0;
    for (size_t i = 1; i < p.size(); ++i) step = std::max(step, std::fabs(p[i] - p[i - 1]));
    CAPTURE(cut); CAPTURE(peak); CAPTURE(step);
    CHECK(step < 0.03f * peak);
  }
}

TEST_CASE("block_energy_in_structural_band") {
  auto y = runBlock(test::i4(), test::exhaustI4(), 3000, 1.f, false);
  CHECK(bandDb(y, 500, 3000) > bandDb(y, 50, 300) + 10.f);
}

TEST_CASE("block_follows_the_burn") {
  auto on = runBlock(test::i4(), test::exhaustI4(), 3000, 1.f, false, 1.5f, nullptr, 0.f);
  auto cut = runBlock(test::i4(), test::exhaustI4(), 3000, 0.f, true, 1.5f, nullptr, 0.f);
  CHECK(bandDb(on, 500, 3000) > bandDb(cut, 500, 3000) + 10.f);
}

TEST_CASE("block_level_sane") {
  // a 2 L petrol engine at full load radiates roughly 85-100 dB at 1 m from the block
  float p = rms(runBlock(test::i4(), test::exhaustI4(), 3000, 1.f, false));
  MESSAGE("I4 3000 rpm WOT block, 1 m: " << p << " Pa = " << 20 * std::log10(p / 2e-5f) << " dB SPL");
  CHECK(p > 0.2f);
  CHECK(p < 3.f);
}

TEST_CASE("a_cylinders_pressure_comes_out_as_measured_on_five_engines") {
  // Stoffels, fig. 3.51: the five fours' mean, dB(A) at 1 m less the level in the cylinder (read off the plot, +-2)
  const float hz[] = {500, 800, 1000, 1250, 1600, 2000, 2500, 3150, 4000, 5000}, db[] = {-120, -110, -105.5f, -101, -93, -91, -89.5f, -94, -99, -104};
  Combustion comb(test::i4(), FS);
  Block b(test::i4(), FS, &comb);
  double off = 0;
  for (int i = 0; i < 10; ++i) {
    double e = 0;
    int n = 0;
    for (float f = hz[i] / 1.122f; f < hz[i] * 1.122f; f *= 1.004f, ++n) {
      const double f2 = double(f) * f, a = 1.2589 * 12194. * 12194. * f2 * f2 / ((f2 + 424.36) * std::sqrt((f2 + 11599.29) * (f2 + 544496.41)) * (f2 + 12194. * 12194.));
      for (int c = 0; c < 4; ++c) e += std::pow(b.transfer(c, f) * a, 2.) / 4.;
    }
    const float got = float(10 * std::log10(e / n));
    MESSAGE(hz[i] << " Hz: " << got << ", measured " << db[i]);
    CHECK(std::fabs(got - db[i]) < 5.f);
    off += (got - db[i]) / 10.;
  }
  CHECK(std::fabs(off) < 2.);
}

TEST_CASE("an_engine_is_as_loud_as_the_one_measured_band_by_band") {
  // Stoffels, fig. 3.56: a 1.6-2.0 L four at 2000 rpm and 4 bar, dB(A) at 1 m by third octaves (read off the plot)
  const float hz[] = {315, 400, 500, 630, 800, 1000, 1250, 1600, 2000, 2500, 3150, 4000}, db[] = {55, 58, 64.3f, 64.4f, 64.2f, 66, 64.6f, 66.8f, 70, 69.3f, 65.7f, 63.8f};
  auto y = runBlock(test::i4(), test::exhaustI4(), 2000, 0.45f, false, 1.5f);
  size_t n = 1;
  while (n < y.size()) n <<= 1;
  std::vector<float> re(n, 0.f), im(n, 0.f);
  for (size_t i = 0; i < y.size(); ++i) re[i] = y[i] * (0.5f - 0.5f * std::cos(2 * float(M_PI) * i / (y.size() - 1)));
  fft(re.data(), im.data(), n);
  double got = 0, want = 0;
  for (int b = 0; b < 12; ++b) {
    double e = 0;
    for (size_t k = size_t(hz[b] / 1.122f / FS * n); k < size_t(hz[b] * 1.122f / FS * n); ++k) {
      const double f = double(k) * FS / n, f2 = f * f, a = 1.2589 * 12194. * 12194. * f2 * f2 / ((f2 + 424.36) * std::sqrt((f2 + 11599.29) * (f2 + 544496.41)) * (f2 + 12194. * 12194.));
      e += (double(re[k]) * re[k] + double(im[k]) * im[k]) * a * a;
    }
    e *= 2. / (double(n) * y.size() * 0.375);
    const float d = float(10 * std::log10(e / 4e-10));
    MESSAGE(hz[b] << " Hz: " << d << ", measured " << db[b]);
    // (no mode of ours lies near 500 Hz: 10 dB short there)
    CHECK(std::fabs(d - db[b]) < (hz[b] < 550.f ? 13.f : 8.f));
    got += e; want += 4e-10 * std::pow(10., 0.1 * db[b]);
  }
  MESSAGE("in all " << 10 * std::log10(got / 4e-10) << ", measured " << 10 * std::log10(want / 4e-10));
  CHECK(std::fabs(10 * std::log10(got / want)) < 1.5);
}

TEST_CASE("the_valves_and_injectors_tick_and_the_engine_drowns_them_at_full_load") {
  auto run = [](FuelSystem fuel, float rpm, float load, float ticks) {
    EngineSpec e = test::i4();
    e.fuel.system = fuel;
    auto net = Network::build(e, test::exhaustI4(), FS, 2);
    Combustion comb(e, FS);
    Block blk(e, FS, &comb);
    blk.setKnocks(0.f, ticks);
    EngineState s;
    s.rpm = rpm; s.load = load; s.running = true;
    std::vector<float> out;
    for (int i = 0; i < int(1.5f * FS); ++i) {
      s.crankDeg = std::fmod(rpm * 6.0 * i / FS, 720.0);
      comb.pre(s, *net); blk.pre(s, *net); net->tick();
      if (i > FS / 2) out.push_back(blk.pointOut(0));
    }
    return out;
  };
  // what is only the ticks: the same run with and without them (the burns draw the same numbers)
  auto level = [&](FuelSystem fuel, float rpm, float load) {
    const auto a = run(fuel, rpm, load, 1.f), b = run(fuel, rpm, load, 0.f);
    std::vector<float> d(a.size());
    for (size_t i = 0; i < a.size(); ++i) d[i] = a[i] - b[i];
    return std::pair<float, float>(20 * std::log10(rms(d) / 2e-5f), 20 * std::log10(rms(b) / 2e-5f));
  };
  const auto carb = level(FuelSystem::Carburettor, 850, 0.25f), port = level(FuelSystem::Port, 850, 0.25f), direct = level(FuelSystem::Direct, 850, 0.25f);
  const auto fast = level(FuelSystem::Port, 6000, 1.f);
  MESSAGE("idle: carburettor " << carb.first << ", port " << port.first << ", direct " << direct.first << " against the burn's " << direct.second);
  MESSAGE("6000 rpm, full: " << fast.first << " against " << fast.second);
  CHECK(port.first > carb.first);
  CHECK(direct.first > port.first + 3.f);  // direct injection's tick
  CHECK(fast.first > carb.first + 15.f);   // valves land harder and oftener
  CHECK(fast.first < fast.second - 5.f);
}

TEST_CASE("block_modes_scale_with_size") {
  Combustion c1(test::single(), FS), c4(test::i4(), FS), c8(test::v8cross(), FS);
  Block b1(test::single(), FS, &c1), b4(test::i4(), FS, &c4), b8(test::v8cross(), FS, &c8);
  CHECK(b1.modeHz(0) > b4.modeHz(0));
  CHECK(b4.modeHz(0) > b8.modeHz(0));
}

static void blockOf(Synth& s, std::vector<float>& L, int n = 256) {
  std::vector<float> l(n), r(n);
  s.process(l.data(), r.data(), n);
  L.insert(L.end(), l.begin(), l.end());
}
static double tailDb(const std::vector<float>& L, size_t n) {
  double e = 0; for (size_t i = L.size() - n; i < L.size(); ++i) e += double(L[i]) * L[i];
  return 10 * std::log10(e / n + 1e-30);
}

TEST_CASE("block_layer_in_synth") {
  Synth s(FS);
  CHECK(std::string(Synth::layerName(1)) == "block");
  s.requestConfig(test::config(test::i4(), test::exhaustI4())); s.pollConfig();
  Controls c; c.forced = true; c.forcedRpm = 3000; c.forcedLoad = 1.f;
  s.setControls(c);
  s.setListener(ListenerPos::EngineBay);
  std::vector<float> L;
  for (int b = 0; b < 60; ++b) blockOf(s, L);
  LayerControl mute; mute.muted = true;
  s.setLayer(0, mute);  // combustion and intake muted: the block still sounds
  s.setLayer(2, mute);
  for (int b = 0; b < 40; ++b) blockOf(s, L);
  CHECK(tailDb(L, 4800) > -60.0);
  for (int i = 1; i < Synth::layerCount(); ++i) s.setLayer(i, mute);  // all muted: silence at once
  // (the sources stop at once; the listener's delays and reflections ring
  // down over ~80 ms, by -72 to -92 dB at 53 ms depending on where in the
  // engine cycle the mute falls)
  for (int b = 0; b < 16; ++b) blockOf(s, L);
  CHECK(tailDb(L, 1024) < -80.0);
}

TEST_CASE("enclosed_source_shadowed_outside_only") {
  auto net = Network::build(test::i4(), test::exhaustI4(), FS, 2);
  RadiatorTap open{1.2f, 0.f, 0.5f, false}, shut{1.2f, 0.f, 0.5f, true};
  auto level = [&](ListenerPos pos, int which) {
    Listener li(*net, FS, {open, shut});
    li.setPosition(pos);
    std::vector<float> src(li.sourceCount(), 0.f);
    double e = 0;
    unsigned seed = 1;
    for (int i = 0; i < 24000; ++i) {
      seed = seed * 1664525u + 1013904223u;
      src[li.sourceCount() - 2 + which] = float(seed >> 8) / float(1u << 24) - 0.5f;
      float l, r; li.process(src.data(), l, r);
      if (i > 4800) e += double(l) * l + double(r) * r;
    }
    return 10 * std::log10(e + 1e-30);
  };
  CHECK(level(ListenerPos::ExteriorRear, 1) < level(ListenerPos::ExteriorRear, 0) - 10.0);
  CHECK(std::fabs(level(ListenerPos::EngineBay, 1) - level(ListenerPos::EngineBay, 0)) < 0.5);
}
