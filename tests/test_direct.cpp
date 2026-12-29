// The cheap engine sound (es/Direct.h) against the full model it is taken from, and the other cars' way to the ear.
#include "DirectFit.h"
#include "es/Direct.h"
#include "es/Fft.h"
#include "es/PresetIO.h"
#include "es/Synth.h"
#include "es/layers/Rolling.h"
#include <cmath>
#include <cstdio>
#include <doctest/doctest.h>
#include <filesystem>
#include <fstream>
#include <new>
#include <sstream>

using namespace es;

namespace {
std::string slurp(const std::string& p) {
  std::ifstream f(p, std::ios::binary);
  std::stringstream s; s << f.rdbuf();
  return s.str();
}
CarConfig preset(const char* name) {
  auto c = parseConfig(slurp(std::string(ES_SOUND_DIR) + "/presets/" + name + ".json"), nullptr);
  REQUIRE(c);
  return *c;
}
std::shared_ptr<const DirectTable> table(const char* name) {
  auto t = DirectTable::read(std::string(ES_SOUND_DIR) + "/presets/direct/" + name + ".esd");
  REQUIRE_MESSAGE(t, name);
  return t;
}
double db(const std::vector<float>& x, size_t from = 0) {
  double e = 0;
  for (size_t i = from; i < x.size(); ++i) e += double(x[i]) * x[i];
  return 10. * std::log10(e / double(x.size() - from) + 1e-30) + 94.;
}
// thirds of an octave, dB
std::array<double, kDirectBands> thirds(const std::vector<float>& x) {
  constexpr size_t N = 8192;
  std::vector<double> p(N / 2, 0.);
  std::vector<float> re(N), im(N);
  int frames = 0;
  for (size_t a = 0; a + N <= x.size(); a += N / 2, ++frames) {
    for (size_t i = 0; i < N; ++i) { re[i] = x[a + i] * float(0.5 - 0.5 * std::cos(2. * M_PI * double(i) / N)); im[i] = 0.f; }
    fft(re.data(), im.data(), N);
    for (size_t k = 0; k < N / 2; ++k) p[k] += double(re[k]) * re[k] + double(im[k]) * im[k];
  }
  std::array<double, kDirectBands> out{};
  for (int b = 0; b < kDirectBands; ++b) {
    double e = 1e-30;
    for (size_t k = 1; k < N / 2; ++k) {
      const double f = double(k) * 48000. / N;
      if (f >= directBandHz(b) * 0.8909 && f < directBandHz(b) * 1.1225) e += p[k];
    }
    out[size_t(b)] = 10. * std::log10(e / frames);
  }
  return out;
}
std::vector<float> voice(const DirectTable& t, float rpm, float load, float seconds) {
  DirectVoice v(48000.f);
  v.setTable(&t);
  v.set(rpm, load, load < 0.02f, true);
  std::vector<float> x(size_t(48000.f * seconds) + 24000u);
  v.process(x.data(), int(x.size()));
  x.erase(x.begin(), x.begin() + 24000);
  return x;
}
}  // namespace

TEST_CASE("direct_every_preset_has_its_table") {
  int n = 0;
  for (const auto& e : std::filesystem::directory_iterator(std::string(ES_SOUND_DIR) + "/presets")) {
    if (e.path().extension() != ".json") continue;
    ++n;
    const auto t = table(e.path().stem().string().c_str());
    CHECK_MESSAGE(t->source == directSource(slurp(e.path().string())),
                  e.path().stem().string() << ": the preset has changed; run es-render --preset P.json --direct presets/direct/P.esd");
    for (const DirectNode& k : t->node)
      for (const auto& c : k.order) REQUIRE(std::isfinite(std::norm(c)));
  }
  CHECK(n >= 12);
}

TEST_CASE("direct_sounds_as_the_full_model_does") {
  // speeds and loads between the table's own; the light load is where the flow through the valve turns round
  struct { const char* car; float rpm, load; } at[] = {{"i4_na", 3100.f, 0.9f}, {"v8_crossplane", 2300.f, 0.9f}, {"flat4_turbo_unequal", 4420.f, 0.35f}, {"v8_crossplane", 4300.f, 0.f}};
  for (const auto& a : at) {
    const std::vector<float> full = render::steadyFull(preset(a.car), a.rpm, a.load, 1.5f), cheap = voice(*table(a.car), a.rpm, a.load, 1.5f);
    INFO(a.car << " " << a.rpm << " rpm, load " << a.load << ": full " << db(full) << " dB, cheap " << db(cheap));
    CHECK(std::fabs(db(full) - db(cheap)) < 3.);
    const auto f = thirds(full), c = thirds(cheap);
    double top = -1e9, sum = 0;
    int n = 0;
    for (double v : f) top = std::max(top, v);
    for (int b = 0; b < kDirectBands; ++b)
      if (f[size_t(b)] > top - 40.) { const double d = f[size_t(b)] - c[size_t(b)]; sum += d * d; ++n; }
    INFO("thirds of an octave: rms difference " << std::sqrt(sum / n) << " dB");
    CHECK(std::sqrt(sum / n) < 4.);
  }
}

TEST_CASE("direct_a_shift_with_the_foot_down_bangs_where_the_full_model_does") {
  // the turbo four cuts its spark and fires late; heard with the foot down, not as with it off
  const auto t = table("flat4_turbo_unequal");
  REQUIRE(t->held.size() == t->rpm.size());
  auto say = [&](const DirectTable& of, bool off, bool held) {
    DirectVoice v(48000.f);
    v.setTable(&of);
    v.set(6200.f, off ? 0.f : 1.7f, off, true, held);
    std::vector<float> x(96000);
    v.process(x.data(), int(x.size()));
    return db(x, 24000);
  };
  const double full = db(render::steadyFull(preset("flat4_turbo_unequal"), 6200.f, t->load.back(), 1.5f, nullptr, -1, true));
  const double cut = say(*t, false, true), off = say(*t, true, false), down = say(*t, false, false);
  MESSAGE("6200 rpm: the full model cut " << full << " dB; the cheap one " << cut << ", foot down " << down << ", foot off " << off);
  CHECK(std::fabs(cut - full) < 3.);
  CHECK(cut > off + 3.);
  // one whose box closes the throttle has no such row, and is heard as with the foot off
  const auto plain = table("i4_na");
  CHECK(plain->held.empty());
  CHECK(say(*plain, false, true) == doctest::Approx(say(*plain, true, false)).epsilon(0.001));
}

TEST_CASE("direct_voice_follows_the_crank_and_stops_with_it") {
  const auto t = table("i6");
  // its strongest order's pitch is the firing rate's: three a turn
  const std::vector<float> x = voice(*t, 4000.f, 1.f, 1.f);
  double best = 0, at = 0;
  for (double f = 150.; f < 250.; f += 0.5) {
    std::complex<double> s{0, 0};
    for (size_t i = 0; i < x.size(); ++i) s += double(x[i]) * std::polar(1., -2. * M_PI * f * double(i) / 48000.);
    if (std::norm(s) > best) { best = std::norm(s); at = f; }
  }
  CHECK(at == doctest::Approx(200.).epsilon(0.01));
  DirectVoice v(48000.f);
  v.setTable(t.get());
  v.set(4000.f, 1.f, false, true);
  std::vector<float> a(24000), b(48000);
  v.process(a.data(), int(a.size()));
  v.set(0.f, 0.f, false, false);
  v.process(b.data(), int(b.size()));
  CHECK(db(b, 40000) < db(a, 8000) - 60.);
}

TEST_CASE("another_car_passes") {
  // 40 m/s past a listener 5 m off the road: higher coming than going by (c + v) / (c - v), louder nearer, and from
  // the left ear to the right as it goes from left to right
  OtherCars o(48000.f);
  auto table6 = table("i6");
  o.setTable(0, table6);
  const float v = 40.f, rpm = 6000.f;
  std::vector<float> L, R, l(256), r(256);
  for (int k = 0; k * 256 < 48000 * 6; ++k) {
    const float t = float(k) * 256.f / 48000.f;
    OtherCarsState s;
    s.car[0] = OtherCar{};
    s.car[0].x = 5.f; s.car[0].y = 120.f - v * t; s.car[0].rpm = rpm; s.car[0].load = 1.f; s.car[0].running = s.car[0].on = true;
    o.write(s);
    o.process(l.data(), r.data(), 256);
    L.insert(L.end(), l.begin(), l.end());
    R.insert(R.end(), r.begin(), r.end());
  }
  auto pitch = [&](float from) {
    double best = 0, at = 0;
    for (double f = 240.; f < 370.; f += 0.5) {
      std::complex<double> s{0, 0};
      for (size_t i = 0; i < 24000; ++i) s += double(L[size_t(from * 48000.f) + i] + R[size_t(from * 48000.f) + i]) * std::polar(1., -2. * M_PI * f * double(i) / 48000.);
      if (std::norm(s) > best) { best = std::norm(s); at = f; }
    }
    return at;
  };
  auto level = [&](const std::vector<float>& x, float from) { return db(std::vector<float>(x.begin() + long(from * 48000.f), x.begin() + long((from + 0.3f) * 48000.f))); };
  CHECK(pitch(1.f) == doctest::Approx(300. * 343. / (343. - 40.)).epsilon(0.015));
  CHECK(pitch(5.f) == doctest::Approx(300. * 343. / (343. + 40.)).epsilon(0.015));
  CHECK(level(L, 2.95f) > level(L, 1.f) + 15.);
  CHECK(level(L, 2.0f) > level(R, 2.0f) + 1.);
  CHECK(level(R, 4.5f) > level(L, 4.5f) + 1.);
  // no step anywhere, for all that the game speaks to it only now and then
  for (float x : L) REQUIRE(std::isfinite(x));
}

TEST_CASE("another_cars_tyres_are_heard_at_the_rolling_layers_level") {
  // an engine that is off: the tyres alone. A level sum of the sourced octaves, 8 dB under the power at 1 m
  const auto t = table("i4_na");
  DirectVoice v(48000.f);
  v.setTable(t.get());
  v.set(0.f, 0.f, false, false);
  v.setRoad(30.f, 0);
  std::vector<float> x(96000);
  v.process(x.data(), int(x.size()));
  double want = 0;
  for (int b = 0; b < Rolling::kBands; ++b) want += std::pow(10., (Rolling::powerDb(b, 30.f) - 8.) / 10.);
  CHECK(db(x, 24000) == doctest::Approx(10. * std::log10(want)).epsilon(0.015));
}

TEST_CASE("another_cars_slide_and_crash_are_heard_once_and_from_their_distance") {
  auto t = table("i4_na");
  auto rmsAfter = [&](float dist, bool slide, float hit, std::vector<float>* paused = nullptr) {
    OtherCars o(48000.f);
    o.setTable(0, t);
    OtherCarsState s;
    OtherCar& c = s.car[0];
    c.on = true;  // (engine off, standing: only what is asked for)
    c.x = dist;
    c.surface = 0;
    std::vector<float> l(4800), r(4800);
    o.write(s);
    for (int k = 0; k < 10; ++k) o.process(l.data(), r.data(), 4800);
    if (slide) for (TyreContact& w : c.tyres) { w.load = 3500; w.slipSpeed = 10; w.slipRatio = 0.3f; }
    if (hit > 0) c.blow = {1, hit, 1, 0};
    o.write(s);
    double e = 0;
    float most = 0;
    for (int k = 0; k < 5; ++k) { o.process(l.data(), r.data(), 4800); for (float v : l) { e += v * v; most = std::max(most, std::fabs(v)); } }
    if (paused) {
      for (int k = 0; k < 20; ++k) o.process(l.data(), r.data(), 4800);
      o.write(OtherCarsState{});
      for (int k = 0; k < 10; ++k) o.process(l.data(), r.data(), 4800);
      o.write(s);
      for (int k = 0; k < 3; ++k) { o.process(l.data(), r.data(), 4800); paused->insert(paused->end(), l.begin(), l.end()); }
    }
    return std::pair<double, float>(std::sqrt(e / 24000), most);
  };
  const auto idle = rmsAfter(10, false, 0), slide = rmsAfter(10, true, 0), slideFar = rmsAfter(40, true, 0);
  std::vector<float> resumed;
  const auto crash = rmsAfter(10, false, 13.4f, &resumed);
  float again = 0;
  for (float v : resumed) again = std::max(again, std::fabs(v));
  MESSAGE("10 m: idle " << idle.first << ", sliding " << slide.first << " Pa, at 40 m " << slideFar.first << "; a 30 mph crash peaks " << crash.second << " Pa, after a pause " << again);
  CHECK(idle.first < 1e-3);
  CHECK(slide.first > 0.05);
  CHECK(slide.first < 0.6);
  CHECK(slide.first / slideFar.first == doctest::Approx(4.).epsilon(0.25));
  CHECK(20 * std::log10(crash.second / 20e-6f) == doctest::Approx(122).epsilon(0.05));  // 145 at 1 m, 20 less at 10, split between two ears
  CHECK(again < 1e-3f);
}

TEST_CASE("another_cars_blow_off_valve_is_heard_as_the_full_models_jet_through_its_bonnet") {
  // a turbo that has just been lifted off: venting from 1 bar of boost. The engine is off, so that this is all there is
  auto t = table("flat4_turbo_unequal");
  auto level = [&](Vent v, float dist) {
    OtherCars o(48000.f);
    o.setTable(0, t);
    OtherCarsState s;
    s.car[0].on = true;
    s.car[0].x = dist;
    s.car[0].vent = v;
    o.write(s);
    std::vector<float> l(48000), r(48000);
    for (int k = 0; k + 256 <= 48000; k += 256) o.process(&l[size_t(k)], &r[size_t(k)], 256);
    return db(l, 24000);
  };
  // the jet alone, bare, at 1 m
  VentJet jet;
  jet.set({0.08f, 200000.f}, 48000.f);
  std::vector<float> bare(48000);
  uint32_t rng = 1;
  for (float& x : bare) { rng = rng * 1664525u + 1013904223u; x = jet.next((float(rng >> 8) / 8388608.f - 1.f) * 1.732f); }
  const double at10 = level({0.08f, 200000.f}, 10.f), at20 = level({0.08f, 200000.f}, 20.f), none = level({}, 10.f);
  MESSAGE("bare at 1 m " << db(bare) << " dB; at 10 m through the bonnet, one ear " << at10 << ", at 20 m " << at20 << ", valve shut " << none);
  CHECK(at10 < db(bare) - 20. - 10. - 3.);  // the distance, the bonnet, half to each ear; and its muffling
  CHECK(at10 > at20 + 5.);
  CHECK(none < at10 - 60.);
}

TEST_CASE("cars_of_one_model_at_one_speed_are_not_one_engine_through_a_phaser") {
  // told the same revs, no two of eight, nor any of them and the player's own, turn within 0.3 % of each other
  const auto t = table("v8_flatplane");
  std::vector<double> hz{4. * 6000. / 60.};
  for (int i = 0; i < 8; ++i) {
    DirectVoice v(48000.f, uint32_t(i + 1));
    v.setOne(i);
    v.setTable(t.get());
    v.set(6000.f, 1.f, false, true);
    std::vector<float> x(4 * 48000);
    v.process(x.data(), int(x.size()));
    double best = 0, at = 0;
    for (double f = 385.; f < 415.; f += 0.1) {  // its firing note's fourth order
      std::complex<double> s{0, 0}, turn = std::polar(1., -2. * M_PI * f / 48000.), w{1, 0};
      for (float q : x) { s += double(q) * w; w *= turn; }
      if (std::norm(s) > best) { best = std::norm(s); at = f; }
    }
    for (double other : hz) { CAPTURE(at); CHECK(std::fabs(at / other - 1.) > 0.003); }
    CHECK(std::fabs(at / 400. - 1.) < 0.02);
    hz.push_back(at);
  }
}
