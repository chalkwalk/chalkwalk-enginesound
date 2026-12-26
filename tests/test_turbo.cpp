// Turbo (DESIGN §6.3): shaft model in the vehicle, sound layer.
#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/Fft.h"
#include "es/Synth.h"
#include "es/TurboModel.h"
#include "es/Vehicle.h"
#include <algorithm>
#include <cmath>
#include <vector>

using namespace es;
static constexpr float FS = 48000.f;

static TurboSpec turbo(float dia = 0.052f) {
  TurboSpec t; t.fitted = true; t.compressorDiameter = dia; t.turbineAR = 0.63f;
  t.mainBlades = 6; t.splitterBlades = 6; t.wastegateBoostPa = 80000.f; t.blowOffValve = true;
  return t;
}

// Forced rpm and load; returns the state every 10 ms.
static std::vector<EngineState> runForced(const TurboSpec& t, float rpm, float load, float seconds) {
  Vehicle v(test::flat4(), test::hatch(), FS, t);
  Controls c; c.forced = true; c.forcedRpm = rpm; c.forcedLoad = load;
  v.setControls(c);
  std::vector<EngineState> out;
  for (int i = 0; i < int(seconds * FS); ++i) {
    const auto& s = v.step();
    if (i % 480 == 0) out.push_back(s);
  }
  return out;
}

TEST_CASE("turbo_spools_and_builds_boost") {
  auto s = runForced(turbo(), 5000, 1.f, 4.f);
  MESSAGE("turbo " << s.back().turboRpm << " rpm, boost " << s.back().boostPa << " Pa");
  CHECK(s.back().turboRpm > 60000.f);
  CHECK(s.back().turboRpm < 250000.f);
  CHECK(s.back().boostPa > 0.6f * 80000.f);
  auto na = runForced(TurboSpec{}, 5000, 1.f, 1.f);
  CHECK(na.back().boostPa == 0.f);
  CHECK(na.back().turboRpm == 0.f);
}

TEST_CASE("wastegate_caps_boost") {
  for (float rpm : {4000.f, 6500.f}) {
    auto s = runForced(turbo(), rpm, 1.f, 5.f);
    float mx = 0; for (auto& x : s) mx = std::max(mx, x.boostPa);
    CAPTURE(rpm);
    CHECK(mx < 1.15f * 80000.f);
    // settles at the set boost (closed-loop trim), steady
    float lo = 1e9f, hi = 0;
    for (size_t i = s.size() - 100; i < s.size(); ++i) { lo = std::min(lo, s[i].boostPa); hi = std::max(hi, s[i].boostPa); }
    CHECK(lo > 0.95f * 80000.f);
    CHECK(hi < 1.05f * 80000.f);
  }
}

TEST_CASE("clutch_holds_boosted_torque") {
  // WOT in 3rd under full boost: engine and wheels stay locked together
  Vehicle v(test::flat4(), test::hatch(), FS, turbo());
  const auto car = test::hatch();
  const float g = car.gearRatios[2] * car.finalDrive;
  v.reset(2500, 2500.f / 60.f * 2.f * float(M_PI) / g * car.wheelRadius, true, 3);
  Controls c; c.throttle = 1.f; c.clutch = 1.f; c.gear = 3;
  v.setControls(c);
  float maxBoost = 0, worstSlip = 0;
  for (int i = 0; i < int(5 * FS); ++i) {
    const auto& s = v.step();
    maxBoost = std::max(maxBoost, s.boostPa);
    if (s.rpm > 6000.f) break;  // before the limiter
    const float wheelRpm = s.speedMs / car.wheelRadius * g * 60.f / (2.f * float(M_PI));
    if (i > int(0.5f * FS)) worstSlip = std::max(worstSlip, std::fabs(s.rpm - wheelRpm) / s.rpm);
  }
  CHECK(maxBoost > 0.5f * 80000.f);
  CHECK(worstSlip < 0.02f);
}

TEST_CASE("bigger_turbo_lags_more") {
  auto t50 = [](float dia) {
    auto s = runForced(turbo(dia), 4500, 1.f, 8.f);
    for (size_t i = 0; i < s.size(); ++i) if (s[i].boostPa > 0.5f * 80000.f) return float(i) * 0.01f;
    return 99.f;
  };
  const float small = t50(0.046f), big = t50(0.062f);
  MESSAGE("time to half boost: small " << small << " s, big " << big << " s");
  CHECK(small < 3.f);
  CHECK(big > small * 1.3f);
}

TEST_CASE("boost_raises_load_when_driving") {
  auto maxLoad = [](const TurboSpec& t) {
    Vehicle v(test::flat4(), test::hatch(), FS, t);
    v.reset(3000, 15, true, 2);
    Controls c; c.throttle = 1.f; c.clutch = 1.f; c.gear = 2;
    v.setControls(c);
    float mx = 0;
    for (int i = 0; i < int(6 * FS); ++i) mx = std::max(mx, v.step().load);
    return mx;
  };
  CHECK(maxLoad(turbo()) > 1.4f);
  CHECK(maxLoad(TurboSpec{}) <= 1.001f);
}

TEST_CASE("turbine_pressure_above_boost_is_physical") {
  auto s = runForced(turbo(), 5500, 1.f, 4.f).back();
  CHECK(s.turbineInPa > 0.f);
  CHECK(s.turbineInPa < 3.5e5f);
}

// --- sound ---
static std::shared_ptr<CarConfig> turboCar(bool fitted, bool bov = true) {
  auto c = test::config(test::flat4(), test::exhaustFlat4Unequal());
  c->turbo = turbo(); c->turbo.fitted = fitted; c->turbo.blowOffValve = bov;
  return c;
}
struct Run { std::vector<float> L, ear; std::vector<EngineState> st; };
static Run synthRun(std::shared_ptr<CarConfig> cfg, int soloLayer, std::vector<std::pair<float, float>> phases) {
  Synth s(FS);
  s.requestConfig(cfg); s.pollConfig();
  s.setListener(ListenerPos::EngineBay);
  s.setMasterGain(0.05f);
  if (soloLayer >= 0) { LayerControl solo; solo.solo = true; s.setLayer(soloLayer, solo); }
  Run r;
  std::vector<float> l(256), rr(256);
  for (auto [load, secs] : phases) {
    Controls c; c.forced = true; c.forcedRpm = 5000; c.forcedLoad = load;
    s.setControls(c);
    for (int i = 0; i < int(secs * FS); i += 256) {
      s.process(l.data(), rr.data(), 256);
      for (int k = 0; k < 256; ++k) r.L.push_back(0.5f * (l[k] + rr[k]));  // both channels: sources lie to one side
      r.ear.insert(r.ear.end(), l.begin(), l.end());
      Meters m; if (s.readMeters(m)) r.st.push_back(m.state);
    }
  }
  return r;
}
static double rmsDb(const std::vector<float>& x, size_t a, size_t b) {
  double e = 0; for (size_t i = a; i < b; ++i) e += double(x[i]) * x[i];
  return 10 * std::log10(e / double(b - a) + 1e-30);
}

TEST_CASE("turbo_layer_registered") {
  CHECK(Synth::layerCount() >= 4);
  CHECK(std::string(Synth::layerName(3)) == "turbo");
}

TEST_CASE("whine_at_blade_pass") {
  auto r = synthRun(turboCar(true), 3, {{1.f, 4.f}});
  const float trpm = r.st.back().turboRpm;
  const float fb = 6.f * trpm / 60.f;  // main blades
  REQUIRE(fb > 500.f); REQUIRE(fb < 20000.f);
  // last 0.5 s: energy within ±3% of the blade-pass line against the band around it
  // (one ear: the sound reaches the other later, and adding the two cancels some frequencies)
  std::vector<float> x(r.ear.end() - 24000, r.ear.end());
  size_t n = 32768;
  std::vector<float> re(n, 0.f), im(n, 0.f);
  for (size_t i = 0; i < x.size(); ++i) re[i] = x[i] * (0.5f - 0.5f * std::cos(2 * float(M_PI) * i / (x.size() - 1)));
  fft(re.data(), im.data(), n);
  auto band = [&](float f0, float f1) {
    double s = 0; for (size_t k = size_t(f0 / FS * n); k <= size_t(f1 / FS * n); ++k) s += re[k] * re[k] + im[k] * im[k];
    return s / double(size_t(f1 / FS * n) - size_t(f0 / FS * n) + 1);
  };
  const double line = band(fb * 0.97f, fb * 1.03f), around = 0.5 * (band(fb * 0.8f, fb * 0.9f) + band(fb * 1.1f, fb * 1.2f));
  MESSAGE("blade pass " << fb << " Hz, line/around " << 10 * std::log10(line / around) << " dB");
  CHECK(10 * std::log10(line / around) > 10.0);
}

// energy in a band (dB) over samples [a, a + 16384)
static double bandDb(const std::vector<float>& x, size_t a, float f0, float f1) {
  const size_t n = 16384;
  std::vector<float> re(n), im(n, 0.f);
  for (size_t i = 0; i < n; ++i) re[i] = x[a + i] * (0.5f - 0.5f * std::cos(2 * float(M_PI) * i / (n - 1)));
  fft(re.data(), im.data(), n);
  double e = 0;
  for (size_t k = size_t(f0 / FS * n); k <= size_t(f1 / FS * n); ++k) e += re[k] * re[k] + im[k] * im[k];
  return 10 * std::log10(e + 1e-30);
}

TEST_CASE("blow_off_on_lift") {
  // the vented jet peaks near 0.2·u/d ≈ 2.4 kHz
  const size_t lift = size_t(4.f * FS);
  auto r = synthRun(turboCar(true), 3, {{1.f, 4.f}, {0.f, 1.f}});
  auto nb = synthRun(turboCar(true, false), 3, {{1.f, 4.f}, {0.f, 1.f}});
  // (the compressor's whoosh shares the band, so compare with and without the
  // valve just after the lift, and the valve's hiss against its own tail)
  const double after = bandDb(r.L, lift + 1200, 1000, 5000), tail = bandDb(r.L, lift + 31000, 1000, 5000);
  const double noValve = bandDb(nb.L, lift + 1200, 1000, 5000);
  MESSAGE("1-5 kHz just after lift: valve " << after << " dB, no valve " << noValve << " dB; valve 0.65 s on " << tail << " dB");
  CHECK(after > noValve + 3.0);
  CHECK(after > tail + 10.0);
}

TEST_CASE("turbine_muffles_exhaust") {
  // combustion solo, forced load: the turbine restriction absorbs pulses
  auto hi = [](const std::vector<float>& x) { return rmsDb(x, x.size() - 48000, x.size()); };
  auto withT = synthRun(turboCar(true), 0, {{0.8f, 3.f}}), without = synthRun(turboCar(false), 0, {{0.8f, 3.f}});
  MESSAGE("exhaust with turbine " << hi(withT.L) << " dB, without " << hi(without.L) << " dB");
  CHECK(hi(withT.L) < hi(without.L) - 3.0);
}

TEST_CASE("na_engine_turbo_layer_silent") {
  auto r = synthRun(turboCar(false), 3, {{1.f, 1.f}});
  CHECK(rmsDb(r.L, r.L.size() / 2, r.L.size()) < -100.0);
}

// --- compressor surge (no blow-off valve) ---
struct Flow { std::vector<float> kgs; };
static Flow liftOff(bool bov, float seconds = 1.5f) {
  TurboSpec t = turbo(); t.blowOffValve = bov;
  Vehicle v(test::flat4(), test::hatch(), FS, t);
  Controls c; c.forced = true; c.forcedRpm = 5000; c.forcedLoad = 1.f;
  v.setControls(c);
  for (int i = 0; i < int(4 * FS); ++i) v.step();
  c.forcedLoad = 0.f; v.setControls(c);
  Flow f;
  for (int i = 0; i < int(seconds * FS); ++i) f.kgs.push_back(v.step().turbo.compressorKgS);
  return f;
}
static int reversals(const std::vector<float>& x, size_t from, size_t to) {
  int n = 0;
  for (size_t i = from + 1; i < to; ++i) if (x[i - 1] >= 0.f && x[i] < 0.f) ++n;
  return n;
}

TEST_CASE("surge_flutter_without_blow_off_valve") {
  auto f = liftOff(false);
  const int n = reversals(f.kgs, 0, size_t(1.0f * FS));
  MESSAGE("surge cycles in the first second after lift: " << n);
  CHECK(n >= 4);   // flutter, not one reversal
  CHECK(n <= 40);  // a flutter (a few to tens of Hz), not a numerical buzz
}

TEST_CASE("no_surge_with_blow_off_valve_or_at_full_throttle") {
  auto f = liftOff(true);
  CHECK(reversals(f.kgs, 0, f.kgs.size()) == 0);
  // steady full throttle: forward flow throughout
  TurboSpec t = turbo();
  Vehicle v(test::flat4(), test::hatch(), FS, t);
  Controls c; c.forced = true; c.forcedRpm = 5000; c.forcedLoad = 1.f; v.setControls(c);
  float mn = 1e9f;
  for (int i = 0; i < int(4 * FS); ++i) { float k = v.step().turbo.compressorKgS; if (i > int(FS)) mn = std::min(mn, k); }
  CHECK(mn > 0.f);
}

TEST_CASE("surge_flutter_dies_as_the_shaft_slows") {
  auto f = liftOff(false, 6.f);
  const int early = reversals(f.kgs, 0, size_t(FS)), late = reversals(f.kgs, size_t(5 * FS), size_t(6 * FS));
  MESSAGE("surge cycles: first second " << early << ", sixth second " << late);
  CHECK(late < early);
}

TEST_CASE("surge_flutter_is_heard") {
  // turbo solo, after the lift: the flutter's low-frequency pulses through the intake
  const size_t lift = size_t(4.f * FS);
  auto nb = synthRun(turboCar(true, false), 3, {{1.f, 4.f}, {0.f, 1.f}});
  auto bo = synthRun(turboCar(true, true), 3, {{1.f, 4.f}, {0.f, 1.f}});
  const double flutter = bandDb(nb.L, lift + 2400, 30, 500), valve = bandDb(bo.L, lift + 2400, 30, 500);
  MESSAGE("30-500 Hz after lift: flutter " << flutter << " dB, with valve " << valve << " dB");
  CHECK(flutter > valve + 10.0);
}

TEST_CASE("whine_tone_over_whoosh_like_the_reference") {
  // Supra dyno reference at the plateau: the blade-pass tone's energy within ±200 Hz
  // stands 12.3 dB over the broadband density in the same width (9-12 kHz)
  auto r = synthRun(turboCar(true), 3, {{1.f, 4.f}});
  std::vector<float> x(r.L.end() - 72000, r.L.end());
  const size_t n = 1 << 17;
  std::vector<float> re(n, 0.f), im(n, 0.f);
  for (size_t i = 0; i < x.size(); ++i) re[i] = x[i] * (0.5f - 0.5f * std::cos(2 * float(M_PI) * i / (x.size() - 1)));
  fft(re.data(), im.data(), n);
  const float fb = 6.f * r.st.back().turboRpm / 60.f;
  double tone = 0, rest = 0; int nt = 0, nr = 0;
  for (size_t k = size_t((fb - 2000) / FS * n); k < size_t((fb + 2000) / FS * n); ++k) {
    const float f = float(k) * FS / n;
    const double p = double(re[k]) * re[k] + double(im[k]) * im[k];
    if (std::fabs(f - fb) < 200.f) { tone += p; ++nt; } else { rest += p; ++nr; }
  }
  const double ratio = 10 * std::log10(tone / (rest / nr * nt));
  MESSAGE("tone over broadband in 400 Hz: " << ratio << " dB (reference 12.3)");
  CHECK(ratio > 6.0);
  CHECK(ratio < 20.0);
}

TEST_CASE("turbo_runs_as_well_in_the_races_coarser_steps") {
  // the other cars' (race/sim/HeardTurbo.h) take 4000 steps a second, the player's own 48000: the same boost, and the same venting
  EngineSpec e;
  TurboSpec s;
  s.fitted = true;
  s.wastegateBoostPa = 100000.f;
  struct R { float steady = 0, most = 0, vent = 0, vented = 0; };
  auto run = [&](float fs) {
    TurboModel m(s, e, fs);
    const float vd = displacement(e);
    R r;
    for (int i = 0; i < int(6.f * fs); ++i) {
      const float now = float(i) / fs;
      const bool lift = now > 4.f;
      const float pm = lift ? 0.3f * 101325.f : m.state().chargePa, rpm = 5500.f;
      m.step(0.85f * pm / (287.f * 320.f) * vd * rpm / 120.f, pm / 101325.f, rpm, lift, lift);
      if (!lift) { r.most = std::max(r.most, m.state().chargePa); r.steady = m.state().chargePa; }
      r.vent = std::max(r.vent, m.state().bovKgS);
      r.vented += m.state().bovKgS / fs;
    }
    return r;
  };
  const R fine = run(48000.f), coarse = run(4000.f);
  MESSAGE("steady " << fine.steady << " / " << coarse.steady << " Pa, most " << fine.most << " / " << coarse.most << ", vented " << fine.vented << " / " << coarse.vented << " kg");
  CHECK(coarse.steady == doctest::Approx(fine.steady).epsilon(0.03));
  CHECK(coarse.most == doctest::Approx(fine.most).epsilon(0.05));
  CHECK(coarse.vent == doctest::Approx(fine.vent).epsilon(0.05));
  CHECK(coarse.vented == doctest::Approx(fine.vented).epsilon(0.05));
}
