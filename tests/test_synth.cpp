#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/Direct.h"
#include "es/Synth.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <new>
#include <thread>
#include <vector>

using namespace es;
static constexpr float FS = 48000.f;

// Allocation counter for no_alloc_in_process (counts every global new).
static std::atomic<long> gAllocs{0};
void* operator new(std::size_t n) {
  gAllocs.fetch_add(1, std::memory_order_relaxed);
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
// (the no-throw forms too: std::stable_sort takes its room by them, and the address checker's own would not match the free below)
void* operator new(std::size_t n, const std::nothrow_t&) noexcept {
  gAllocs.fetch_add(1, std::memory_order_relaxed);
  return std::malloc(n ? n : 1);
}
void operator delete(void* p, const std::nothrow_t&) noexcept { std::free(p); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

static void block(Synth& s, std::vector<float>& L, std::vector<float>& R, int n = 256) {
  L.resize(n); R.resize(n);
  s.process(L.data(), R.data(), n);
}

TEST_CASE("master_output_bounded") {
  Synth s(FS);
  auto cfg = test::config(test::v12(), test::exhaustV12());
  cfg->engine.fuel.system = FuelSystem::Carburettor;  // pops on every lift-off
  s.requestConfig(cfg); s.pollConfig();
  std::vector<float> L, R;
  float peak = 0;
  for (int b = 0; b < int(10 * FS / 256); ++b) {
    Controls c; c.throttle = (b / 150) % 2 ? 0.f : 1.f; c.gear = 1 + std::min(4, b / 400);
    s.setControls(c);
    block(s, L, R);
    for (int i = 0; i < 256; ++i) peak = std::max({peak, std::fabs(L[i]), std::fabs(R[i])});
  }
  CHECK(peak <= 1.0f);
  CHECK(peak > 0.01f);
}

TEST_CASE("spec_swap_is_click_free") {
  Synth s(FS);
  auto cfg = test::config(test::i4(), test::exhaustI4());
  s.requestConfig(cfg); s.pollConfig();
  Controls c; c.forced = true; c.forcedRpm = 3000; c.forcedLoad = 0.7f;
  s.setControls(c);
  std::vector<float> L, R, hist;
  for (int b = 0; b < int(1.0f * FS / 256); ++b) { block(s, L, R); hist.insert(hist.end(), L.begin(), L.end()); }
  auto cfg2 = std::make_shared<CarConfig>(*cfg);
  for (auto& h : cfg2->exhaust.headers) h.length *= 1.2f;
  s.requestConfig(cfg2); s.pollConfig();
  std::vector<float> fade;
  for (int b = 0; b < int(0.1f * FS / 256); ++b) { block(s, L, R); fade.insert(fade.end(), L.begin(), L.end()); }
  auto maxStep = [](const std::vector<float>& x, size_t a, size_t b) {
    float m = 0; for (size_t i = a + 1; i < b; ++i) m = std::max(m, std::fabs(x[i] - x[i - 1])); return m; };
  float before = maxStep(hist, hist.size() - size_t(0.1f * FS), hist.size());
  float during = maxStep(fade, 0, fade.size());
  CHECK(during <= 1.5f * before);
}

TEST_CASE("no_alloc_with_the_other_cars") {
  OtherCars others(FS);
  auto tab = DirectTable::read(std::string(ES_SOURCE_DIR) + "/presets/direct/i6.esd");
  REQUIRE(tab);
  Synth s(FS);
  s.setOthers(&others);
  s.requestConfig(test::config(test::i4(), test::exhaustI4())); s.pollConfig();
  OtherCarsState st;
  for (int i = 0; i < kMaxOthers; ++i) {
    others.setTable(i, tab);
    OtherCar& c = st.car[i];
    c.x = 4.f + 6.f * float(i); c.y = 2.f; c.rpm = 3000.f + 400.f * float(i); c.load = 0.8f; c.speed = 30.f; c.running = c.on = true;
  }
  std::vector<float> L(256), R(256);
  s.process(L.data(), R.data(), 256);
  const long before = gAllocs.load();
  for (int i = 0; i < 300; ++i) {
    for (auto& c : st.car) { c.x += 0.1f; c.on = (i / 60) % 2 == 0; }
    others.write(st);
    s.process(L.data(), R.data(), 256);
  }
  CHECK(gAllocs.load() == before);
}

TEST_CASE("no_alloc_in_process") {
  Synth s(FS);
  s.requestConfig(test::config(test::v8cross(), test::exhaustV8())); s.pollConfig();
  std::vector<float> L(256), R(256);
  s.setListener(ListenerPos::Cabin);
  s.setClosed(true);
  s.process(L.data(), R.data(), 256);  // swap-in happens here
  long before = gAllocs.load();
  for (int i = 0; i < 1000; ++i) s.process(L.data(), R.data(), 256);
  CHECK(gAllocs.load() == before);
}

TEST_CASE("solo_and_mute") {
  Synth s(FS);
  s.requestConfig(test::config(test::i4(), test::exhaustI4())); s.pollConfig();
  Controls c; c.forced = true; c.forcedRpm = 3000; c.forcedLoad = 0.8f;
  s.setControls(c);
  std::vector<float> L, R;
  for (int b = 0; b < 100; ++b) block(s, L, R);
  LayerControl lc; lc.muted = true;
  for (int i = 0; i < Synth::layerCount(); ++i) s.setLayer(i, lc);
  for (int b = 0; b < int(1.5f * FS / 256); ++b) block(s, L, R);
  double e = 0; for (float v : L) e += v * v;
  double db = 10 * std::log10(e / L.size() + 1e-30);
  CHECK(db < -80.0);
}

TEST_CASE("meters_report_cpu") {
  Synth s(FS);
  s.requestConfig(test::config(test::i4(), test::exhaustI4())); s.pollConfig();
  std::vector<float> L, R;
  block(s, L, R);
  Meters m;
  REQUIRE(s.readMeters(m));
  CHECK(m.layerMicros[0] > 0);
  CHECK(m.networkMicros > 0);
}

// Everything the game does to the sound from its own thread, while the sound runs on another. (What it can break shows best under
// the thread checker: cmake -DCMAKE_CXX_FLAGS=-fsanitize=thread, docs/COMPLETED.md)
TEST_CASE("cars_and_switches_changed_while_the_sound_runs") {
  Synth s(FS);
  const std::shared_ptr<const CarConfig> cars[3] = {test::config(test::i4(), test::exhaustI4()), test::config(test::v8cross(), test::exhaustV8()),
                                                    test::config(test::v12(), test::exhaustV12())};
  s.requestConfig(cars[0]); s.pollConfig();
  std::atomic<bool> stop{false};
  std::atomic<int> blocks{0}, bad{0};
  std::thread sound([&] {
    std::vector<float> L(256), R(256);
    while (!stop.load()) {
      s.process(L.data(), R.data(), 256);
      for (int i = 0; i < 256; ++i) if (!(std::fabs(L[size_t(i)]) <= 1.f && std::fabs(R[size_t(i)]) <= 1.f)) bad.fetch_add(1);
      blocks.fetch_add(1);
    }
  });
  Meters m;
  for (int k = 0; k < 24; ++k) {
    s.requestConfig(cars[(k + 1) % 3]);
    if (k % 4 == 1) s.requestConfig(cars[k % 3]);  // changed again before the first was built
    const int from = blocks.load();
    for (int f = 0; blocks.load() < from + 24; ++f) {  // some 0.13 s of sound: past the crossfade
      s.pollConfig();
      Controls c; c.throttle = float(k % 2); c.gear = 1 + k % 4;
      s.setControls(c);
      s.setListener(k % 3 ? ListenerPos::Cabin : ListenerPos::ExteriorRear);
      s.setEar(-0.4f, 0.3f + 0.01f * float(k), 1.1f);
      s.setClosed(k % 2 == 0);
      s.setMounts(1.f + float(k % 2), 1.f);
      LayerControl lc; lc.muted = k % 5 == 0; lc.solo = k % 7 == 0; lc.level = 0.5f + 0.02f * float(k);
      s.setLayer(k % Synth::layerCount(), lc);
      s.readMeters(m);
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  }
  stop.store(true);
  sound.join();
  CHECK(bad.load() == 0);
}
