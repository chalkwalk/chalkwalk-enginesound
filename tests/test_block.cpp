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
                                   float seconds = 1.5f, std::vector<float>* p0 = nullptr) {
  auto net = Network::build(e, x, FS, 2);
  net->setGasTemperature(800, 500, true);
  Combustion comb(e, FS);
  Block blk(e, FS, &comb);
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
  auto on = runBlock(test::i4(), test::exhaustI4(), 3000, 1.f, false);
  auto cut = runBlock(test::i4(), test::exhaustI4(), 3000, 0.f, true);
  CHECK(bandDb(on, 500, 3000) > bandDb(cut, 500, 3000) + 10.f);
}

TEST_CASE("block_level_sane") {
  // a 2 L petrol engine at full load radiates roughly 85-100 dB at 1 m from the block
  float p = rms(runBlock(test::i4(), test::exhaustI4(), 3000, 1.f, false));
  MESSAGE("I4 3000 rpm WOT block, 1 m: " << p << " Pa = " << 20 * std::log10(p / 2e-5f) << " dB SPL");
  CHECK(p > 0.2f);
  CHECK(p < 3.f);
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
