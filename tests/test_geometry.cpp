#include <doctest/doctest.h>
#include "es/EngineSpec.h"
#include "TestConfigs.h"
#include <algorithm>
#include <cmath>

using namespace es;

static EngineSpec make(Layout l, float bankAngle, std::vector<float> pins,
                       std::vector<int> bank, std::vector<int> order) {
  EngineSpec e;
  e.layout = l; e.cylinders = (int)pins.size(); e.bankAngleDeg = bankAngle;
  e.crankPinDeg = pins; e.bank = bank; e.firingOrder = order;
  e.bore = 0.086f; e.stroke = 0.086f; e.conRod = 0.145f; e.compressionRatio = 10.f;
  return e;
}
// gaps between successive firings, in firing order, wrapping at 720
static std::vector<float> gapsInOrder(const EngineSpec& e, const std::vector<float>& a) {
  std::vector<float> g;
  for (size_t i = 0; i < e.firingOrder.size(); ++i) {
    float x = a[e.firingOrder[i] - 1], y = a[e.firingOrder[(i + 1) % e.firingOrder.size()] - 1];
    g.push_back(std::fmod(y - x + 720.f, 720.f));
  }
  return g;
}
static std::vector<float> bankGaps(const EngineSpec& e, const std::vector<float>& a, int b) {
  std::vector<float> t;
  for (int c = 0; c < e.cylinders; ++c) if (e.bank[c] == b) t.push_back(a[c]);
  std::sort(t.begin(), t.end());
  std::vector<float> g;
  for (size_t i = 0; i < t.size(); ++i) g.push_back(std::fmod(t[(i + 1) % t.size()] - t[i] + 720.f, 720.f));
  return g;
}

TEST_CASE("i4_even_180") {
  auto e = make(Layout::Inline, 0, {0, 180, 180, 0}, {0, 0, 0, 0}, {1, 3, 4, 2});
  auto a = firingAngles(e);
  REQUIRE(a.size() == 4);
  CHECK(a[0] == doctest::Approx(0)); CHECK(a[1] == doctest::Approx(540));
  CHECK(a[2] == doctest::Approx(180)); CHECK(a[3] == doctest::Approx(360));
}

TEST_CASE("crossplane_v8_uneven_per_bank") {
  auto e = make(Layout::V, 90, {0, 0, 90, 90, 270, 270, 180, 180}, {0, 1, 0, 1, 0, 1, 0, 1},
                {1, 8, 4, 3, 6, 5, 7, 2});
  auto a = firingAngles(e);
  REQUIRE(a.size() == 8);
  for (float g : gapsInOrder(e, a)) CHECK(g == doctest::Approx(90));
  auto bg = bankGaps(e, a, 0);
  CHECK(std::count_if(bg.begin(), bg.end(), [](float g) { return std::fabs(g - 90) < 1e-3; }) >= 1);
  CHECK(std::count_if(bg.begin(), bg.end(), [](float g) { return std::fabs(g - 270) < 1e-3; }) >= 1);
}

TEST_CASE("flatplane_v8_even_per_bank") {
  auto e = make(Layout::V, 90, {0, 180, 180, 0, 0, 180, 180, 0}, {0, 0, 0, 0, 1, 1, 1, 1},
                {1, 5, 3, 7, 4, 8, 2, 6});
  auto a = firingAngles(e);
  REQUIRE(a.size() == 8);
  for (float g : gapsInOrder(e, a)) CHECK(g == doctest::Approx(90));
  for (int b = 0; b < 2; ++b)
    for (float g : bankGaps(e, a, b)) CHECK(g == doctest::Approx(180));
}

TEST_CASE("flat4_180") {
  auto e = make(Layout::Flat, 180, {0, 180, 180, 0}, {0, 1, 0, 1}, {1, 3, 2, 4});
  auto a = firingAngles(e);
  REQUIRE(a.size() == 4);
  for (float g : gapsInOrder(e, a)) CHECK(g == doctest::Approx(180));
}

TEST_CASE("oddfire_v6_90") {
  auto e = make(Layout::V, 90, {0, 0, 120, 120, 240, 240}, {1, 0, 1, 0, 1, 0}, {1, 6, 5, 4, 3, 2});
  auto a = firingAngles(e);
  REQUIRE(a.size() == 6);
  auto g = gapsInOrder(e, a);
  std::sort(g.begin(), g.end());
  CHECK(g[0] == doctest::Approx(90)); CHECK(g[2] == doctest::Approx(90));
  CHECK(g[3] == doctest::Approx(150)); CHECK(g[5] == doctest::Approx(150));
}

TEST_CASE("inconsistent_spec_gives_empty") {
  // an I4 whose firing order fires two cylinders at the same TDC cannot be realised
  auto e = make(Layout::Inline, 0, {0, 180, 180, 0}, {0, 0, 0, 0}, {1, 4, 2, 3});
  CHECK(firingAngles(e).empty());
}

TEST_CASE("displacement_2l") {
  auto e = make(Layout::Inline, 0, {0, 180, 180, 0}, {0, 0, 0, 0}, {1, 3, 4, 2});
  CHECK(displacement(e) == doctest::Approx(1.998e-3).epsilon(1e-3));
}

TEST_CASE("cylinder_volume_tdc_bdc") {
  auto e = make(Layout::Inline, 0, {0, 180, 180, 0}, {0, 0, 0, 0}, {1, 3, 4, 2});
  float vd = displacement(e) / 4, vc = vd / (e.compressionRatio - 1);
  CHECK(cylinderVolume(e, 0) == doctest::Approx(vc).epsilon(1e-4));
  CHECK(cylinderVolume(e, 180) == doctest::Approx(vc + vd).epsilon(1e-4));
  CHECK(cylinderVolume(e, 360) == doctest::Approx(vc).epsilon(1e-4));
}

TEST_CASE("volume_slope_matches_finite_differences") {
  const EngineSpec e = test::i4();
  for (float deg = -350.f; deg < 360.f; deg += 17.f) {
    const VolumeSlope vs = cylinderVolumeSlope(e, deg);
    const double h = 0.5, hr = h * M_PI / 180.0;
    const double vp = cylinderVolume(e, float(deg + h)), vm = cylinderVolume(e, float(deg - h)), v0 = cylinderVolume(e, deg);
    CHECK(vs.v == doctest::Approx(v0).epsilon(1e-5));
    CHECK(vs.dv == doctest::Approx((vp - vm) / (2 * hr)).epsilon(1e-2).scale(1e-4));
    CHECK(vs.d2v == doctest::Approx((vp - 2 * v0 + vm) / (hr * hr)).epsilon(5e-2).scale(1e-3));
  }
}
