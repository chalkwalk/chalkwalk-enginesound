// A car heard from beside the road (es/AirPath.h, Beside): television's way of hearing a race.
#include "es/AirPath.h"
#include "es/PresetIO.h"
#include "es/Synth.h"
#include <algorithm>
#include <cmath>
#include <doctest/doctest.h>
#include <fstream>
#include <sstream>
#include <vector>

using namespace es;

namespace {
constexpr float kFs = 48000.f;
// a tone through the air; where: its place at each block
template <class F> std::vector<float> heard(float hz, float seconds, F where, float vx = 0.f) {
  AirPath air(kFs);
  std::vector<float> out;
  const int blocks = int(seconds * kFs) / AirPath::kStep;
  for (int b = 0, i = 0; b < blocks; ++b) {
    float to[3];
    where(float(b * AirPath::kStep) / kFs, to);
    const float vel[3] = {vx, 0.f, 0.f};
    air.aim(to, AirPath::kStep, vel);
    for (int s = 0; s < AirPath::kStep; ++s, ++i) {
      float l = 0.f, r = 0.f;
      air.step(std::sin(2.f * float(M_PI) * hz * float(i) / kFs), true, float(s + 1) / float(AirPath::kStep), l, r);
      out.push_back(l);
    }
    air.done();
  }
  return out;
}
float pitch(const std::vector<float>& x, float from, float to) {  // by its rises through nothing
  int first = -1, last = -1, n = 0;
  for (int i = int(from * kFs) + 1; i < int(to * kFs); ++i)
    if (x[size_t(i - 1)] < 0.f && x[size_t(i)] >= 0.f) { if (first < 0) first = i; else ++n; last = i; }
  return n > 0 ? float(n) * kFs / float(last - first) : 0.f;
}
}  // namespace

TEST_CASE("a_car_passing_a_camera_rises_and_falls_in_pitch") {
  // 50 m/s, from 100 m before to 100 m past, 5 m off
  const auto x = heard(500.f, 4.f, [](float t, float* to) { to[0] = -100.f + 50.f * t; to[1] = 5.f; to[2] = 0.f; }, 50.f);
  CHECK(pitch(x, 0.1f, 0.35f) == doctest::Approx(500.f / (1.f - 50.f / 343.f)).epsilon(0.01));  // (from the first: after a cut too)
  CHECK(pitch(x, 0.6f, 1.2f) == doctest::Approx(500.f / (1.f - 50.f / 343.f)).epsilon(0.01));
  CHECK(pitch(x, 3.f, 3.8f) == doctest::Approx(500.f / (1.f + 50.f / 343.f)).epsilon(0.01));
}

TEST_CASE("a_cut_to_another_camera_neither_clicks_nor_falls_silent") {
  const float hz = 200.f;
  const auto x = heard(hz, 3.f, [](float t, float* to) { to[0] = t < 2.f ? 25.f : -30.f; to[1] = 5.f; to[2] = 0.f; });
  const auto level = [&](float a, float b) { float e = 0.f; for (int i = int(a * kFs); i < int(b * kFs); ++i) e += x[size_t(i)] * x[size_t(i)]; return std::sqrt(e / ((b - a) * kFs)); };
  const auto jump = [&](float a, float b) { float m = 0.f; for (int i = int(a * kFs) + 1; i < int(b * kFs); ++i) m = std::max(m, std::fabs(x[size_t(i)] - x[size_t(i - 1)])); return m; };
  CHECK(jump(1.99f, 2.3f) < 1.6f * jump(1.f, 1.9f));  // (no step sharper than the tone's own)
  CHECK(level(2.01f, 2.05f) > 0.25f * level(1.f, 1.9f));
}

TEST_CASE("a_broadcast_is_loud_from_near_and_far") {
  std::stringstream s;
  s << std::ifstream(std::string(ES_SOUND_DIR) + "/presets/i4_na.json").rdbuf();
  auto cfg = parseConfig(s.str(), nullptr);
  REQUIRE(cfg);
  const auto level = [&](float away, float mic) {  // dB re full scale, at the usual volume
    Synth synth(kFs);
    synth.setMasterGain(0.3f);
    synth.requestConfig(std::make_shared<CarConfig>(*cfg));
    synth.pollConfig();
    Controls c;
    c.external = true;
    c.externalRpm = 5000.f;
    c.externalSpeedMs = 30.f;
    c.gear = 3;
    c.throttle = 1.f;
    c.beside.on = mic > 0.f;
    c.beside.x = away; c.beside.y = 3.f; c.beside.z = -2.f; c.beside.near = mic;
    synth.setControls(c);
    std::vector<float> l(4800), r(4800);
    double e = 0;
    for (int b = 0; b < 45; ++b) {
      synth.process(l.data(), r.data(), 4800);
      for (int i = 0; b >= 35 && i < 4800; ++i) { REQUIRE(std::isfinite(l[size_t(i)])); e += double(l[size_t(i)]) * l[size_t(i)]; }
    }
    return 10. * std::log10(e / (10. * 4800.) + 1e-20);
  };
  const double behind = level(0.f, 0.f), near_ = level(10.f, 10.f), far_ = level(100.f, 10.f), tall = level(20.f, 20.f);
  MESSAGE("from behind it " << behind << " dB, 10 m off " << near_ << ", 100 m off " << far_ << ", 20 m off from a camera that far back " << tall);
  CHECK(near_ > behind - 2.);
  CHECK(near_ < -12.);
  CHECK(near_ - far_ > 4.);  // (20 dB by distance: a third of it left, so it still comes and goes)
  CHECK(near_ - far_ < 10.);
  CHECK(std::fabs(near_ - tall) < 2.);
}
