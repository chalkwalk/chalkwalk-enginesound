#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/Network.h"
#include <cmath>
#include <random>

using namespace es;

TEST_CASE("v12_test_config_fires_evenly") {
  auto a = firingAngles(test::v12());
  REQUIRE(a.size() == 12);
  for (int k = 0; k < 12; ++k) CHECK(a[k] == doctest::Approx(60.f * k));
}

TEST_CASE("builds_every_preset") {
  for (auto& c : test::testConfigs()) {
    CAPTURE(c.name);
    auto net = Network::build(c.e, c.x, 48000, 2);
    REQUIRE(net);
    CHECK(net->radiatorCount() == c.x.outlets);
  }
}

TEST_CASE("passivity_presets") {
  for (auto& c : test::testConfigs()) {
    CAPTURE(c.name);
    auto net = Network::build(c.e, c.x, 48000, 2);
    net->setGasTemperature(800, 450, true);
    for (int i = 0; i < c.e.cylinders; ++i) net->setValve(i, 0, 0);
    net->inject(InjectPoint::Collector, 1e-2f);
    net->tick();
    net->inject(InjectPoint::Collector, 0);
    for (int i = 0; i < 200; ++i) net->tick();
    double last = net->energy();
    bool ok = true, finite = true;
    for (int w = 0; w < 20; ++w) {
      for (int i = 0; i < 4800; ++i) net->tick();
      double e = net->energy();
      finite = finite && std::isfinite(e);
      if (e > last * 1.0001) ok = false;
      last = e;
    }
    CHECK(finite); CHECK(ok);
  }
}

TEST_CASE("extreme_specs_stay_finite") {
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> u(0.f, 1.f);
  for (float hl : {0.001f, 5.f})
    for (int os : {1, 4})
      for (float T : {300.f, 1200.f}) {
        auto x = test::exhaustI4();
        for (auto& h : x.headers) h.length = hl;
        auto net = Network::build(test::i4(), x, 48000, os);
        net->setGasTemperature(T, T, true);
        bool finite = true;
        for (int n = 0; n < 48000; ++n) {
          for (int c = 0; c < 4; ++c) net->setValve(c, (n & 1) ? 1e-3f : 0.f, 5e5f * u(rng));
          net->tick();
          for (int r = 0; r < net->radiatorCount(); ++r) finite = finite && std::isfinite(net->radiated(r));
        }
        CAPTURE(hl); CAPTURE(os); CAPTURE(T);
        CHECK(finite);
      }
}

static int arrival(Network& net, int cyl) {
  std::vector<float> out;
  for (int n = 0; n < 4800; ++n) {
    net.setValve(cyl, n == 0 ? 1e-4f : 0.f, n == 0 ? 1e4f : 0.f);
    net.tick();
    out.push_back(std::fabs(net.radiated(0)));
  }
  float mx = 0; for (float v : out) mx = std::fmax(mx, v);
  for (int n = 0; n < (int)out.size(); ++n) if (out[n] > 0.05f * mx) return n;
  return -1;
}

TEST_CASE("unequal_headers_change_arrival") {
  auto e = test::flat4();
  auto x = test::exhaustFlat4Unequal();
  auto a = Network::build(e, x, 48000, 2);
  auto b = Network::build(e, x, 48000, 2);
  a->setGasTemperature(293, 293, true); b->setGasTemperature(293, 293, true);
  int t1 = arrival(*a, 0), t2 = arrival(*b, 1);
  float expect = (0.80f - 0.45f) / wg::soundSpeed(293) * 48000;
  CHECK(std::fabs((t2 - t1) - expect) <= 2.f);
}
