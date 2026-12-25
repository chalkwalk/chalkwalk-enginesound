#include <doctest/doctest.h>
#include "es/Network.h"
#include "es/layers/Rolling.h"
#include "es/layers/Splash.h"
#include <cmath>
#include <vector>
using namespace es;

namespace {
constexpr float kFs = 48000.f;
struct Bench { EngineState s; Network net; };
std::vector<float> stirred(float watts, float thick, float secs) {
  Bench b;
  Splash sp(kFs);
  b.s.tyres[0].stirW = watts; b.s.tyres[0].thick = thick;
  std::vector<float> y;
  for (int i = 0; i < int(secs * kFs); ++i) { sp.pre(b.s, b.net); if (i > int(0.3f * kFs)) y.push_back(sp.pointOut(0)); }
  return y;
}
float rms(const std::vector<float>& y) { double e = 0; for (float v : y) e += double(v) * v; return float(std::sqrt(e / double(y.size()))); }
// the share of the energy above a frequency (one-pole high-pass twice)
float above(const std::vector<float>& y, float hz) {
  const float k = std::exp(-6.28318f * hz / kFs);
  float l1 = 0, l2 = 0; double e = 0, all = 0;
  for (float v : y) { l1 += (1 - k) * (v - l1); const float h = v - l1; l2 += (1 - k) * (h - l2); const float o = h - l2; e += double(o) * o; all += double(v) * v; }
  return float(e / all);
}
}  // namespace

TEST_CASE("splash_is_as_loud_as_its_share_of_the_power") {
  for (float watts : {300.f, 3000.f}) {
    const float want = std::sqrt(415.f * Splash::kEfficiency * watts / 6.28318f), got = rms(stirred(watts, 0.f, 12.f));
    MESSAGE(watts << " W: " << 20.f * std::log10(got / 2e-5f) << " dB at 1 m, " << 20.f * std::log10(want / 2e-5f) << " meant");
    CHECK(std::fabs(20.f * std::log10(got / want)) < 2.f);
  }
  CHECK(rms(stirred(0.f, 0.f, 1.f)) == 0.f);
}

TEST_CASE("splash_of_mud_is_duller_than_waters") {
  const float water = above(stirred(2000.f, 0.f, 8.f), 1000.f), mud = above(stirred(2000.f, 1.f, 8.f), 1000.f);
  MESSAGE("energy above 1 kHz: water " << water << ", mud " << mud);
  CHECK(water > 0.1f);
  CHECK(mud < 0.3f * water);
}

TEST_CASE("splash_bubbles_ring_at_minnaerts_frequency") {
  CHECK(Splash::hz(1e-3f) == doctest::Approx(3260.f));
  CHECK(Splash::decay(1e-3f) > Splash::decay(1e-2f));
}

TEST_CASE("sand_mud_and_rock_roll_with_sounds_of_their_own") {
  auto dba = [](int surface) {
    static const float A[8] = {-26.2f, -16.1f, -8.6f, -3.2f, 0.f, 1.2f, 1.f, -1.1f};
    float e = 0;
    for (int b = 0; b < 8; ++b) e += std::pow(10.f, 0.1f * (Rolling::powerDb(b, 8.f, surface) + A[b]));
    return 10.f * std::log10(e);
  };
  const float road = dba(0);
  CHECK(dba(8) - road == doctest::Approx(4.f).epsilon(0.15));  // (a rough surface's 4 dB(A): TRL LR 601)
  CHECK(dba(6) < road);
  CHECK(dba(7) < dba(6));
}
