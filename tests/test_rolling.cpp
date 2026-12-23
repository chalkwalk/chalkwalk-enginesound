#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/Listener.h"
#include "es/Fft.h"
#include "es/layers/Rolling.h"
#include <cmath>
#include <vector>

using namespace es;

namespace {
constexpr float FS = 48000.f;

// the four wheels' sounds added in power: energy at 1 m per octave, dB re 20 uPa
std::vector<double> octaves(float kmh, int surface = 0, float load = 3500.f) {
  Rolling ly(FS);
  EngineState s;
  for (TyreContact& t : s.tyres) { t.rollSpeed = kmh / 3.6f; t.load = load; t.surface = surface; }
  Network* net = nullptr;
  std::vector<double> e(Rolling::kBands, 0.0);
  const size_t n = 1 << 17;
  std::vector<float> re[4];
  for (int i = 0; i < 24000; ++i) ly.pre(s, *net);
  for (size_t i = 0; i < n; ++i) {
    ly.pre(s, *net);
    for (int w = 0; w < 4; ++w) re[w].push_back(ly.pointOut(w));
  }
  for (auto& x : re) {
    std::vector<float> im(n, 0.f);
    fft(x.data(), im.data(), n);
    for (size_t k = 1; k < n / 2; ++k) {
      const double f = double(k) * FS / double(n);
      const int b = int(std::floor(std::log2(f / 62.5) + 0.5));
      if (b >= 0 && b < Rolling::kBands) e[size_t(b)] += 2.0 * (double(x[k]) * x[k] + double(im[k]) * im[k]) / double(n) / double(n);
    }
  }
  for (double& v : e) v = 10 * std::log10(v / 4e-10 + 1e-12);
  return e;
}
}  // namespace

// The octave bands of Directive 2021/1226's table F-1, as they come out
TEST_CASE("rolling_noise_has_the_eu_methods_spectrum") {
  for (float kmh : {50.f, 130.f}) {
    const auto e = octaves(kmh);
    double got = 0, want = 0;
    const double aw[8] = {-26.2, -16.1, -8.6, -3.2, 0, 1.2, 1.0, -1.1};
    for (int b = 0; b < Rolling::kBands; ++b) {
      const double p = Rolling::powerDb(b, kmh / 3.6f) - 8.0;
      CAPTURE(kmh); CAPTURE(b);
      CHECK(std::fabs(e[size_t(b)] - p) < 2.5);
      got += std::pow(10, (e[size_t(b)] + aw[b]) / 10); want += std::pow(10, (p + aw[b]) / 10);
    }
    MESSAGE(kmh << " km/h: " << 10 * std::log10(got) - 17.5 << " dB(A) at 7.5 m (table " << 10 * std::log10(want) - 17.5 << ")");
    CHECK(std::fabs(10 * std::log10(got / want)) < 1.0);
  }
}

// Owner, 2026-12-22: no rolling noise on grass or gravel; grass a little quieter than tarmac, gravel louder and of another timbre.
// Gravel is measured (Leipus et al. 2010: +3-4 dB(A) at 50 km/h, +2 at 70); grass is a prior.
TEST_CASE("grass_rolls_quieter_and_gravel_louder_than_tarmac") {
  const double aw[8] = {-26.2, -16.1, -8.6, -3.2, 0, 1.2, 1.0, -1.1};
  auto sum = [&](const std::vector<double>& e, int from, int to) {
    double p = 0;
    for (int b = from; b < to; ++b) p += std::pow(10, (e[size_t(b)] + aw[b]) / 10);
    return 10 * std::log10(p);
  };
  for (float kmh : {30.f, 60.f, 120.f}) {
    const auto road = octaves(kmh, 0), grass = octaves(kmh, 2), gravel = octaves(kmh, 3);
    const double r = sum(road, 0, 8), g = sum(grass, 0, 8) - r, s = sum(gravel, 0, 8) - r;
    MESSAGE(kmh << " km/h, over tarmac: grass " << g << ", gravel " << s << " dB(A)");
    CHECK(g > -4.5); CHECK(g < -1.5);
    CHECK(s > 1.8); CHECK(s < 4.2);
    CHECK(gravel[2] - road[2] > 6);  // 250 Hz: rough ground
    CHECK(grass[5] - road[5] < -4);  // 2 kHz: no tread slap
  }
}

// Gravel glued down with resin (priors): it rumbles as the loose bed does, without its stones' clicks
TEST_CASE("glued_gravel_rumbles_without_the_crunch") {
  const auto road = octaves(80.f, 0), gravel = octaves(80.f, 3), glued = octaves(80.f, 4);
  CHECK(glued[2] - road[2] > 6);
  CHECK(std::fabs(glued[2] - gravel[2]) < 2);
  CHECK(gravel[6] - glued[6] > 5);
}

TEST_CASE("rolling_noise_needs_a_turning_wheel_on_the_ground") {
  for (double v : octaves(100.f, 0, 0.f)) CHECK(v < 0.0);    // in the air
  for (double v : octaves(0.f)) CHECK(v < 0.0);              // parked
}

// Owner, 2026-12-21: the cabin's sound is almost hard panned to one side. (The intake was in the left ear alone.)
TEST_CASE("both_ears_hear_every_source") {
  auto net = Network::build(test::i4(), test::exhaustI4(), FS, 2);
  auto ears = [&](RadiatorTap tap, float hz) {
    Listener li(*net, FS, {tap});
    li.setPosition(ListenerPos::EngineBay);
    std::vector<float> src(size_t(li.sourceCount()), 0.f);
    double a = 0, b = 0;
    for (int i = 0; i < 24000; ++i) {
      src.back() = std::sin(2 * float(M_PI) * hz * float(i) / FS);
      float l, r;
      li.process(src.data(), l, r);
      if (i >= 4800) { a += double(l) * l; b += double(r) * r; }
    }
    return 10 * std::log10(a / b);
  };
  const RadiatorTap left{1.5f, 1.f, 0.9f}, ahead{2.5f, 0.f, 0.9f}, intake{0.9f, 0.45f, 0.6f, true};
  MESSAGE("a source hard left: " << ears(left, 100) << " dB between the ears at 100 Hz, " << ears(left, 5000) << " at 5 kHz; the intake " << ears(intake, 200) << " at 200 Hz");
  CHECK(std::fabs(ears(left, 100)) < 1.0);   // lows go round the head
  CHECK(ears(left, 5000) > 8.0);             // highs do not
  CHECK(ears(left, 5000) < 25.0);
  CHECK(std::fabs(ears(ahead, 5000)) < 0.1);
  CHECK(std::fabs(ears(intake, 200)) < 1.0);
}

// In the cockpit view the ear is where the eye is, not in the engine bay
TEST_CASE("the_cabins_ear_is_the_drivers") {
  auto net = Network::build(test::i4(), test::exhaustI4(), FS, 2);
  auto hear = [&](ListenerPos pos, float y) {
    const RadiatorTap turbo{1.0f, -0.35f, 0.6f, true};
    Listener li(*net, FS, {turbo});
    li.setEar(-0.4f, y, 1.1f);
    li.setPosition(pos);
    std::vector<float> src(size_t(li.sourceCount()), 0.f);
    double a = 0, b = 0;
    for (int i = 0; i < 24000; ++i) {
      src.back() = std::sin(2 * float(M_PI) * 8000.f * float(i) / FS);
      float l, r;
      li.process(src.data(), l, r);
      if (i >= 4800) { a += double(l) * l; b += double(r) * r; }
    }
    return 10 * std::log10(b / a);
  };
  const double bay = hear(ListenerPos::EngineBay, 0.36f), left = hear(ListenerPos::Cabin, 0.36f), mid = hear(ListenerPos::Cabin, -0.35f);
  MESSAGE("a turbo on the right, right ear over left at 8 kHz: engine bay " << bay << " dB, left-hand seat " << left << ", seat in line with it " << mid);
  CHECK(left > 1.0);
  CHECK(left < bay);
  CHECK(std::fabs(mid) < 0.5);
}
