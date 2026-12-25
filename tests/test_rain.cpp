#include <doctest/doctest.h>
#include "es/layers/Rain.h"
#include "es/Synth.h"
#include "TestConfigs.h"
#include <cmath>
#include <vector>

using namespace es;

namespace {
constexpr float FS = 48000.f;
std::vector<float> inside(RainOnCar r, float seconds = 4.f) {
  Rain w(FS);
  std::vector<float> x;
  for (int i = 0; i < int((seconds + 0.5f) * FS); ++i) {
    w.next(r);
    if (i >= int(0.5f * FS)) x.push_back(w.cabin());
  }
  return x;
}
double rms(const std::vector<float>& x) {
  double e = 0;
  for (float v : x) e += double(v) * v;
  return std::sqrt(e / double(x.size()));
}
double dB(double p) { return 20. * std::log10(p / 2e-5); }
// what lies below f
double below(const std::vector<float>& x, float f) {
  const float a = 1.f - std::exp(-2.f * float(M_PI) * f / FS);
  float l = 0, l2 = 0;
  std::vector<float> y;
  for (float v : x) { l += a * (v - l); l2 += a * (l - l2); y.push_back(l2); }
  return rms(y);
}
}  // namespace

TEST_CASE("rain_in_a_stopped_car_is_as_loud_as_its_drops_make_it") {
  // the drops' momentum through a plate's response into the cabin, worked out octave by octave: 42 dB(A), 45 unweighted
  const auto x = inside({6.f, 5.f, 0.f});
  MESSAGE("6 mm/h, stopped: " << dB(rms(x)) << " dB");
  CHECK(dB(rms(x)) > 41.); CHECK(dB(rms(x)) < 49.);
  // twice the rain: twice the power
  CHECK(dB(rms(inside({12.f, 5.f, 0.f}))) - dB(rms(x)) == doctest::Approx(3.).epsilon(0.35));
  // it patters: the drops stand out of it
  double k = 0;
  const double m = rms(x);
  for (float v : x) k += std::pow(double(v) / m, 4.);
  CHECK(k / double(x.size()) > 3.3);
}

TEST_CASE("rain_on_the_windscreen_grows_with_the_speed_it_is_met_at") {
  const double at0 = dB(rms(inside({6.f, 5.f, 0.f}))), at30 = dB(rms(inside({6.f, 24.f, 0.f})));
  MESSAGE("30 m/s: " << at30 << " dB");
  CHECK(at30 - at0 > 15.); CHECK(at30 - at0 < 30.);
}

TEST_CASE("no_rain_and_no_wipers_make_no_sound") {
  Rain w(FS);
  for (int i = 0; i < 20000; ++i) w.next({6.f, 5.f, 1.f});
  float most = 0;
  for (int i = 0; i < 48000; ++i) { w.next({}); if (i > 36000) most = std::max(most, std::fabs(w.cabin()) + std::fabs(w.pointOut(0))); }
  CHECK(most < 1e-5f);
}

TEST_CASE("wipers_are_heard_low_and_flip_at_each_end") {
  Rain w(FS);
  std::vector<float> x;
  for (int i = 0; i < int(4.f * FS); ++i) {
    const float t = float(i) / FS;
    w.next({0.f, 0.f, 2.8f * std::sin(2.f * float(M_PI) * 0.9f * t)});
    x.push_back(w.cabin());
  }
  CHECK(below(x, 1000.f) > 0.7 * rms(x));
  // louder just after a turn (0.556 s: the top) than in the middle of the sweep
  auto part = [&](float a, float b) { return rms({x.begin() + long(a * FS), x.begin() + long(b * FS)}); };
  MESSAGE("flip " << dB(part(0.556f, 0.586f)) << " dB, sweep " << dB(part(0.75f, 0.9f)) << " dB");
  CHECK(part(0.556f, 0.586f) > 2. * part(0.75f, 0.9f));
}

TEST_CASE("rain_is_heard_under_a_roof_and_in_an_open_car") {
  auto heard = [](float mmH, bool closed, bool adapts) {
    Synth s(FS);
    s.requestConfig(test::config(test::i4(), test::exhaustI4()));
    s.pollConfig();
    s.setClosed(closed);
    s.setListener(ListenerPos::Cabin);
    s.setEarAdapts(adapts);
    s.setMasterGain(0.3f);
    Controls c;
    c.external = true;  // (the engine off and standing)
    c.rain = {mmH, 2.f, 0.f};
    s.setControls(c);
    std::vector<float> L(256), R(256), x;
    for (int b = 0; b < int(8.f * FS / 256); ++b) {
      s.process(L.data(), R.data(), 256);
      if (b > int(7.f * FS / 256)) x.insert(x.end(), L.begin(), L.end());
    }
    return rms(x);
  };
  const auto dry = heard(0.f, true, false), wet = heard(6.f, true, false), open = heard(6.f, false, false), raised = heard(6.f, true, true);
  MESSAGE("dry " << dry << ", rain " << wet << ", open car " << open << ", with the ear " << raised);
  CHECK(wet > 5. * dry);
  // (open: no roof drums, but the rain round it is heard: 43 dB outdoors against 42 under the roof)
  CHECK(open > 0.7 * wet);
  CHECK(open < 2. * wet);
  CHECK(raised > 5. * wet);
  CHECK(raised < 10.5 * wet);
}

TEST_CASE("rain_round_a_car_is_heard_outside_it_as_loud_as_measured") {
  // at the game's 6 mm/h: 43 dB(A) on open ground, 52 under trees, 56 among buildings; twice as many ways between
  CHECK(Rain::roundDb({6.f, 0, 0, 0.f, 0.f}) == doctest::Approx(42.6).epsilon(0.01));
  CHECK(Rain::roundDb({6.f, 0, 0, 1.f, 0.f}) == doctest::Approx(51.9).epsilon(0.01));
  CHECK(Rain::roundDb({6.f, 0, 0, 0.f, 1.f}) == doctest::Approx(55.9).epsilon(0.01));
  Rain w(FS);
  std::vector<float> l, r;
  for (int i = 0; i < int(8.f * FS); ++i) {
    w.next({6.f, 0.f, 0.f, 1.f, 0.f});
    if (i > int(5.f * FS)) { l.push_back(w.around(0)); r.push_back(w.around(1)); }
  }
  double both = 0;
  for (size_t i = 0; i < l.size(); ++i) both += double(l[i]) * r[i];
  MESSAGE("under trees " << dB(rms(l)) << " and " << dB(rms(r)) << " dB, below 500 Hz " << dB(below(l, 500.f)));
  CHECK(dB(rms(l)) == doctest::Approx(51.9).epsilon(0.02));
  CHECK(dB(rms(r)) == doctest::Approx(51.9).epsilon(0.02));
  CHECK(std::fabs(both) / double(l.size()) < 0.2 * rms(l) * rms(r));  // (from all sides)
  CHECK(below(l, 500.f) < 0.5 * rms(l));
  // it stops with the rain
  float most = 0;
  for (int i = 0; i < int(8.f * FS); ++i) { w.next({}); if (i > int(7.5f * FS)) most = std::max(most, std::fabs(w.around(0))); }
  CHECK(most < 1e-5f);
}
