#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/Synth.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace es;

namespace {
// the crank's instantaneous speed over the last second of `seconds` held at
// rpm and throttle (crank speed from outside, as the race test bed drives it):
// its peak-to-peak swing as a share of the mean, cycle by cycle (averaged)
float ripple(const EngineSpec& e, const ExhaustSpec& x, float rpm, float throttle, float cov = -1.f, float seconds = 2.f) {
  const float fs = 48000.f;
  Synth s(fs);
  auto cfg = test::config(e, x);
  if (cov >= 0.f) cfg->combustion.covIdle = cfg->combustion.covLoad = cov;
  s.requestConfig(cfg);
  s.pollConfig();
  std::vector<float> L(16), R(16);
  Controls c;
  c.external = true; c.externalRpm = rpm; c.throttle = throttle; c.gear = 0;
  s.setControls(c);
  const int blocks = int(seconds * fs / 16), cycle = std::max(1, int(fs * 120.f / rpm / 16));
  std::vector<float> w;
  Meters m;
  for (int b = 0; b < blocks; ++b) {
    s.process(L.data(), R.data(), 16);
    while (s.readMeters(m)) {}
    if (b > blocks / 2) w.push_back(m.state.crankOmega);
  }
  float sum = 0; int n = 0;
  for (size_t i = 0; i + cycle <= w.size(); i += cycle) {
    const auto [lo, hi] = std::minmax_element(w.begin() + long(i), w.begin() + long(i + cycle));
    const float mean = rpm * float(M_PI) / 30.f;
    sum += (*hi - *lo) / mean; ++n;
  }
  return n ? sum / float(n) : 0.f;
}
}  // namespace

// Crank speed is not even within a cycle: each firing speeds the crank, each
// compression and the pistons' inertia slow it. At idle a four-cylinder's
// swings by a few percent of its speed (misfire detection works on swings of
// 20-60 rpm at 750-850 rpm); a single, with one firing per two turns, swings
// far more; a V8, with four per turn, less.
TEST_CASE("crank_speed_ripples_with_each_firing") {
  const float i4 = ripple(test::i4(), test::exhaustI4(), 850.f, 0.f);
  const float one = ripple(test::single(), test::exhaustSingle(), 850.f, 0.f);
  const float v8 = ripple(test::v8cross(), test::exhaustV8(), 850.f, 0.f);
  const float i4hi = ripple(test::i4(), test::exhaustI4(), 4000.f, 1.f);
  MESSAGE("crank speed swing, peak to peak per cycle: i4 idle " << i4 * 100 << "%, single idle " << one * 100
          << "%, v8 idle " << v8 * 100 << "%, i4 4000 rpm full load " << i4hi * 100 << "%");
  CHECK(i4 > 20.f / 850.f);  // the 20-60 rpm band at idle
  CHECK(i4 < 60.f / 850.f);
  CHECK(one > 2.f * i4);
  CHECK(v8 < i4);
  CHECK(i4hi < i4);  // the flywheel smooths it more at speed
}
