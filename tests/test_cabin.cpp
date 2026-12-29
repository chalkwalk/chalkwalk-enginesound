#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/Listener.h"
#include <cmath>
#include <vector>

using namespace es;

namespace {
constexpr float FS = 48000.f;

// ear levels, dB, of one source ringing over a band of tones (so no single reflection decides it)
struct Ears { double l, r; };
Ears hear(bool closed, float hz, RadiatorTap tap, ListenerPos pos = ListenerPos::Cabin, unsigned open = 0) {
  static auto net = Network::build(test::i4(), test::exhaustI4(), FS, 2);
  double a = 0, b = 0;
  for (int k = 0; k < 12; ++k) {
    Listener li(*net, FS, {tap});
    li.setClosed(closed);
    li.setOpen(open);
    li.setPosition(pos);
    std::vector<float> src(size_t(li.sourceCount()), 0.f);
    const float f = hz * std::pow(2.f, (float(k) - 5.5f) / 24.f);
    for (int i = 0; i < 14400; ++i) {
      src.back() = std::sin(2 * float(M_PI) * f * float(i) / FS);
      float l, r;
      li.process(src.data(), l, r);
      if (i >= 4800) { a += double(l) * l; b += double(r) * r; }
    }
  }
  return {10 * std::log10(a), 10 * std::log10(b)};
}
double both(Ears e) { return 10 * std::log10(std::pow(10, e.l / 10) + std::pow(10, e.r / 10)); }
const RadiatorTap ahead{2.0f, 0.36f, 1.1f, false}, left{-0.4f, 2.0f, 1.1f, false};
}  // namespace

// The measured difference with the windows up: 15-20 dB to 1.6 kHz, 50 dB at 10 kHz (DESIGN §7)
TEST_CASE("a_closed_car_keeps_sound_out_as_measured") {
  for (float hz : {125.f, 250.f, 500.f, 1000.f, 1600.f, 4000.f, 8000.f, 10000.f}) {
    const double d = both(hear(false, hz, ahead)) - both(hear(true, hz, ahead));
    MESSAGE(hz << " Hz: " << d << " dB quieter inside");
    CAPTURE(hz);
    if (hz <= 1600.f) { CHECK(d > 13.0); CHECK(d < 22.0); }
    if (hz == 10000.f) CHECK(std::fabs(d - 50.0) < 4.0);
  }
}

// Reflections reach both ears: a closed cabin leans less than the open air, and hardly at all in the lows
TEST_CASE("a_cabin_evens_out_the_ears") {
  for (float hz : {63.f, 125.f, 250.f, 500.f, 1000.f, 2000.f, 4000.f}) {
    const Ears o = hear(false, hz, left), c = hear(true, hz, left);
    MESSAGE(hz << " Hz from the left: open " << o.l - o.r << " dB, closed " << c.l - c.r);
    CAPTURE(hz);
    // (a small cabin is uneven below ~1 kHz: a half octave may lean a little more than in the open)
    CHECK(std::fabs(c.l - c.r) < std::fabs(o.l - o.r) + 2.0);
    if (hz >= 1000.f) CHECK(std::fabs(c.l - c.r) < 0.7 * std::fabs(o.l - o.r));
  }
}

TEST_CASE("a_cabins_sound_dies_away_in_under_a_tenth_of_a_second") {
  auto net = Network::build(test::i4(), test::exhaustI4(), FS, 2);
  Listener li(*net, FS, {ahead});
  li.setClosed(true);
  li.setPosition(ListenerPos::Cabin);
  std::vector<float> src(size_t(li.sourceCount()), 0.f);
  // a short 1 kHz burst: the energy left after 20 and 60 ms
  std::vector<double> e;
  for (int i = 0; i < 9600; ++i) {
    src.back() = i < 480 ? std::sin(2 * float(M_PI) * 1000.f * float(i) / FS) : 0.f;
    float l, r;
    li.process(src.data(), l, r);
    e.push_back(double(l) * l + double(r) * r);
  }
  auto after = [&](float t) { double s = 0; for (size_t i = 480 + 480 + size_t(t * FS); i < e.size(); ++i) s += e[i]; return 10 * std::log10(s + 1e-30); };
  const double t60 = 60.0 * 0.03 / (after(0.f) - after(0.03f));
  MESSAGE("decay time " << t60 << " s");
  CHECK(t60 > 0.04);
  CHECK(t60 < 0.10);
}

TEST_CASE("outside_the_car_a_cabin_changes_nothing") {
  for (auto pos : {ListenerPos::ExteriorRear, ListenerPos::EngineBay})
    CHECK(both(hear(true, 1000.f, ahead, pos)) == both(hear(false, 1000.f, ahead, pos)));
}

// Tyres come through the floor, not past the windows: the same to a couple of hundred Hz, less and less above
TEST_CASE("a_closed_cars_floor_keeps_more_of_the_tyres_out") {
  const RadiatorTap by{1.3f, 0.78f, 0.05f, false}, under{1.3f, 0.78f, 0.05f, false, true};
  for (float hz : {125.f, 500.f, 1000.f, 2000.f}) {
    const double d = both(hear(true, hz, by)) - both(hear(true, hz, under));
    MESSAGE(hz << " Hz: " << d << " dB more kept out by the floor");
    CAPTURE(hz);
    CHECK(std::fabs(d - 10 * std::log10(1 + hz * hz / 250000.0)) < 1.0);
    CHECK(both(hear(false, hz, by)) == both(hear(false, hz, under)));  // an open car
  }
  CHECK(both(hear(true, 1000.f, by, ListenerPos::ExteriorRear)) == both(hear(true, 1000.f, under, ListenerPos::ExteriorRear)));
}

// A side window broken out: the outside comes in, most from that side, and never more than with no roof at all
TEST_CASE("a_broken_window_lets_the_outside_in_from_its_side") {
  const RadiatorTap right{-0.4f, -2.7f, 1.1f, false};  // (as far off as `left`, from the ear)
  for (float hz : {500.f, 2000.f, 6000.f}) {
    CAPTURE(hz);
    const Ears shut = hear(true, hz, left), mine = hear(true, hz, left, ListenerPos::Cabin, 1u << 1), other = hear(true, hz, left, ListenerPos::Cabin, 1u << 2);
    const Ears away = hear(true, hz, right, ListenerPos::Cabin, 1u << 1), awayShut = hear(true, hz, right), roofless = hear(false, hz, left);
    MESSAGE(hz << " Hz from the left: shut " << both(shut) << " dB, that window gone " << both(mine) << ", the other " << both(other) << ", no roof " << both(roofless) << "; from the right, shut " << both(awayShut) << ", the left window gone " << both(away));
    CHECK(both(mine) > both(shut) + 8.);
    CHECK(both(mine) < both(roofless) + 3.);
    CHECK(both(mine) > both(other) + 3.);
    CHECK(both(mine) - both(shut) > both(away) - both(awayShut) + 3.);
    if (hz >= 2000.f) CHECK(mine.l > mine.r + 2.);
  }
}

TEST_CASE("a_window_that_goes_while_it_sounds_makes_no_step") {
  static auto net = Network::build(test::i4(), test::exhaustI4(), FS, 2);
  Listener li(*net, FS, {left});
  li.setClosed(true);
  li.setPosition(ListenerPos::Cabin);
  std::vector<float> src(size_t(li.sourceCount()), 0.f);
  float was = 0.f, before = 0.f, during = 0.f, after = 0.f;
  for (int i = 0; i < 28800; ++i) {
    if (i == 14400) li.setOpen(1u << 1);
    src.back() = std::sin(2 * float(M_PI) * 200.f * float(i) / FS);
    float l, r;
    li.process(src.data(), l, r);
    float& most = i < 14400 ? before : i < 19200 ? during : after;
    if (i > 4800) most = std::max(most, std::fabs(l - was));
    was = l;
  }
  CHECK(after > 2.f * before);
  CHECK(during < 1.15f * after);
}
