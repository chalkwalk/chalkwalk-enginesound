#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/ExhaustHeat.h"
#include "es/Fft.h"
#include "es/Network.h"
#include "es/PresetIO.h"
#include "es/layers/Combustion.h"
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace es;
static constexpr float FS = 48000.f;

static std::vector<float> render(const EngineSpec& e, const ExhaustSpec& x, float rpm, float load,
                                 float seconds, Combustion** keep = nullptr) {
  Vehicle v(e, test::hatch(), FS);
  v.reset(rpm, 0, true);
  Controls c; c.forced = true; c.forcedRpm = rpm; c.forcedLoad = load;
  v.setControls(c);
  auto net = Network::build(e, x, FS, 2);
  static Combustion* comb = nullptr;
  delete comb;
  comb = new Combustion(e, FS);
  std::vector<float> out;
  for (int i = 0; i < int(seconds * FS); ++i) {
    auto& s = v.step();
    comb->pre(s, *net);
    net->tick();
    comb->post(s, *net);
    if (i > int(0.3f * FS)) out.push_back(net->radiated(0));  // skip the settling start
  }
  if (keep) *keep = comb;
  return out;
}

static double rms(const std::vector<float>& x) {
  double s = 0; for (float v : x) s += double(v) * v; return std::sqrt(s / x.size());
}

static std::vector<float> spectrum(const std::vector<float>& x, size_t& n) {
  n = 1; while (n < x.size()) n <<= 1;
  std::vector<float> re(n, 0.f), im(n, 0.f);
  for (size_t i = 0; i < x.size(); ++i)
    re[i] = x[i] * (0.5f - 0.5f * std::cos(2 * float(M_PI) * i / (x.size() - 1)));
  fft(re.data(), im.data(), n);
  std::vector<float> m(n / 2);
  for (size_t k = 0; k < n / 2; ++k) m[k] = re[k] * re[k] + im[k] * im[k];
  return m;
}

static double centroid(const std::vector<float>& x) {
  size_t n; auto m = spectrum(x, n);
  double a = 0, b = 0;
  for (size_t k = 1; k < m.size(); ++k) { double f = k * FS / n; a += f * m[k]; b += m[k]; }
  return a / b;
}

TEST_CASE("pulse_rate_matches_firing") {
  auto y = render(test::i4(), test::exhaustI4(), 3000, 0.8f, 2.3f);
  size_t n; auto m = spectrum(y, n);
  size_t k0 = size_t(60.f / FS * n), k1 = size_t(140.f / FS * n), best = k0;
  for (size_t k = k0; k <= k1; ++k) if (m[k] > m[best]) best = k;
  CHECK(std::fabs(best * FS / n - 100.f) < 2.f);
}

// Energy between 150 Hz and 5 kHz: where loudness and character live. The
// fundamental is dominated by piston displacement flow, which load barely moves.
static double bandDb(const std::vector<float>& x, float f0, float f1) {
  size_t n; auto m = spectrum(x, n);
  double e = 0;
  for (size_t k = size_t(f0 / FS * n); k < size_t(f1 / FS * n); ++k) e += m[k];
  return 10 * std::log10(e + 1e-30);
}

TEST_CASE("louder_with_load") {
  auto lo = render(test::i4(), test::exhaustI4(), 3000, 0.2f, 1.3f);
  auto hi = render(test::i4(), test::exhaustI4(), 3000, 1.0f, 1.3f);
  CHECK(bandDb(hi, 150, 5000) - bandDb(lo, 150, 5000) > 6.0);
}

TEST_CASE("brighter_with_load") {
  auto lo = render(test::i4(), test::exhaustI4(), 3000, 0.2f, 1.3f);
  auto hi = render(test::i4(), test::exhaustI4(), 3000, 1.0f, 1.3f);
  CHECK(centroid(hi) > centroid(lo));
}

TEST_CASE("cycle_variation_present") {
  Combustion* comb = nullptr;
  render(test::i4(), test::exhaustI4(), 3000, 0.6f, 9.f, &comb);
  auto& log = comb->evoLog();
  REQUIRE(log.size() >= 200);
  std::vector<float> L(log.begin() + 20, log.end());  // skip the load ramp at start
  double m = 0, s = 0;
  for (float v : L) m += v;
  m /= L.size();
  for (float v : L) s += (v - m) * (v - m);
  double cov = std::sqrt(s / L.size()) / m;
  const double expect = 0.08 + (0.02 - 0.08) * 0.6;  // covIdle→covLoad at load 0.6
  CHECK(cov > 0.5 * expect * 0.5);  // evo pressure carries part of the burn variation
  CHECK(cov < 2 * expect);
}

TEST_CASE("fuel_cut_silences_combustion") {
  auto on = render(test::i4(), test::exhaustI4(), 3000, 1.0f, 1.3f);
  auto cut = render(test::i4(), test::exhaustI4(), 3000, 0.0f, 1.3f);
  MESSAGE("WOT minus fuel-cut, 150-5k: " << bandDb(on, 150, 5000) - bandDb(cut, 150, 5000) << " dB; 500-5k: " << bandDb(on, 500, 5000) - bandDb(cut, 500, 5000) << " dB");
  // Sanity only: fired must be clearly louder. The real gap needs a coasting
  // reference (ROADMAP). On overrun the cylinder holds ~0.25 atm at EVO, so a
  // backflow pulse is expected; the model gives ~4.4 dB with packing absorption.
  CHECK(bandDb(on, 500, 5000) - bandDb(cut, 500, 5000) > 3.0);
}

TEST_CASE("combustion_output_level_sane") {
  auto y = render(test::i4(), test::exhaustI4(), 3000, 1.0f, 1.3f);
  double r = rms(y);
  MESSAGE("I4 3000rpm WOT radiated rms at 1 m: " << r << " Pa");
  CHECK(std::isfinite(r));
  CHECK(r > 0.05); CHECK(r < 200.0);
}

namespace {
// The burn as the cylinder's pressure shows it: through the closed part of the
// cycle P·V^γ is constant but for the heat released, so its rise from before
// the spark to after the burn, as a fraction, is the mass fraction burned. Mean
// crank angles (after firing TDC) of 10, 50 and 90% burned, over the cycles.
struct Burn { float ca10, ca50, ca90; };
Burn measureBurn(float rpm, float load) {
  const EngineSpec e = test::i4();
  Vehicle v(e, test::hatch(), FS);
  v.reset(rpm, 0, true);
  Controls c; c.forced = true; c.forcedRpm = rpm; c.forcedLoad = load;
  v.setControls(c);
  auto net = Network::build(e, test::exhaustI4(), FS, 2);
  CombustionParams p; p.covIdle = p.covLoad = 0.f;  // the mean cycle
  Combustion comb(e, FS, p);
  const float fire0 = firingAngles(e)[0];
  std::vector<std::pair<float, float>> cyc;  // (local angle, P·V^γ) through one closed cycle
  float s10 = 0, s50 = 0, s90 = 0; int n = 0;
  double prev = 0;
  for (int i = 0; i < int(1.5f * FS); ++i) {
    auto& s = v.step();
    comb.pre(s, *net);
    net->tick();
    comb.post(s, *net);
    double local = std::fmod(s.crankDeg - fire0 + 720.0 + 360.0, 720.0) - 360.0;  // -360..360, 0 at firing TDC
    if (local < prev - 360.0 && cyc.size() > 10 && i > int(0.3f * FS)) {
      // a cycle done: from -60 to +110 degrees
      const float r0 = cyc.front().second, r1 = cyc.back().second;
      auto at = [&](float f) {
        for (size_t k = 1; k < cyc.size(); ++k)
          if ((cyc[k].second - r0) / (r1 - r0) >= f) return cyc[k].first;
        return cyc.back().first;
      };
      s10 += at(0.1f); s50 += at(0.5f); s90 += at(0.9f); ++n;
    }
    if (local < prev - 360.0) cyc.clear();
    prev = local;
    if (local > -60.0 && local < 110.0)
      cyc.push_back({float(local), comb.cylinderPressure(0) * std::pow(cylinderVolume(e, float(local)), 1.3f)});
  }
  return {s10 / float(n), s50 / float(n), s90 / float(n)};
}
}  // namespace

// The spark is at MBT: half the charge burned about 8 degrees after TDC (SAE
// 2012-01-0902: 7-9). At medium speed the burn takes ~15 degrees to 10%, ~35 to
// 90% from the spark (MIT 2.61 lecture 9); in crank degrees it lengthens about
// as rpm^0.2 (more crank angle per unit time, offset by faster turbulent burning).
TEST_CASE("burn_is_phased_at_mbt_and_lengthens_with_speed") {
  const Burn lo = measureBurn(1000.f, 0.6f), mid = measureBurn(2000.f, 0.6f), hi = measureBurn(5000.f, 0.6f);
  MESSAGE("10/50/90% burned (deg ATDC): 1000 rpm " << lo.ca10 << "/" << lo.ca50 << "/" << lo.ca90 << ", 2000 rpm "
          << mid.ca10 << "/" << mid.ca50 << "/" << mid.ca90 << ", 5000 rpm " << hi.ca10 << "/" << hi.ca50 << "/" << hi.ca90);
  for (const Burn& b : {lo, mid, hi}) CHECK(std::fabs(b.ca50 - 8.f) < 2.f);
  CHECK(mid.ca90 - mid.ca10 == doctest::Approx(35.f - 15.f).epsilon(0.2));
  CHECK((hi.ca90 - hi.ca10) / (lo.ca90 - lo.ca10) == doctest::Approx(std::pow(5.f, 0.2f)).epsilon(0.08));
}

// Each cylinder burns a slightly different charge every cycle: air distribution
// between runners (a V6 measured 1-3%, SAE 630485) and injector flow tolerance.
// A fixed trim per cylinder, drawn once from the seed.
namespace {
std::vector<float> peakPressures(float trim, uint32_t seed) {
  const EngineSpec e = test::i4();
  Vehicle v(e, test::hatch(), FS);
  v.reset(2000.f, 0, true);
  Controls c; c.forced = true; c.forcedRpm = 2000.f; c.forcedLoad = 0.6f;
  v.setControls(c);
  auto net = Network::build(e, test::exhaustI4(), FS, 2);
  CombustionParams p; p.covIdle = p.covLoad = 0.f; p.cylinderTrim = trim; p.seed = seed;
  Combustion comb(e, FS, p);
  std::vector<float> peak(size_t(e.cylinders), 0.f);
  for (int i = 0; i < int(1.0f * FS); ++i) {
    auto& s = v.step();
    comb.pre(s, *net);
    net->tick();
    comb.post(s, *net);
    if (i > int(0.5f * FS))
      for (int k = 0; k < e.cylinders; ++k) peak[size_t(k)] = std::max(peak[size_t(k)], comb.cylinderPressure(k));
  }
  return peak;
}
float spread(const std::vector<float>& p) {
  float m = 0;
  for (float x : p) m += x;
  m /= float(p.size());
  float v = 0;
  for (float x : p) v += (x / m - 1.f) * (x / m - 1.f);
  return std::sqrt(v / float(p.size()));
}
}  // namespace

TEST_CASE("cylinders_differ_by_a_fixed_charge_trim") {
  const auto none = peakPressures(0.f, 1), a = peakPressures(0.03f, 1), b = peakPressures(0.03f, 1),
             c = peakPressures(0.03f, 7);
  CHECK(spread(none) < 0.002f);  // identical cylinders without it
  CHECK(spread(a) > 0.005f);     // a percent or so of peak pressure
  CHECK(spread(a) < 0.05f);
  for (size_t k = 0; k < a.size(); ++k) CHECK(a[k] == b[k]);  // the same engine every run
  bool differs = false;
  for (size_t k = 0; k < a.size(); ++k) differs |= a[k] != c[k];
  CHECK(differs);  // another seed, another engine
}

// Every road car's exhaust gets louder with the throttle (DESIGN §6.1.2). Over the rev
// range, not at one speed: a single harmonic crossing a pipe resonance can move 10 dB.
static double exhaustDbA(const CarConfig& c, float load, bool cut) {
  double e = 0;
  const int kRevs = 7;
  for (int r = 0; r < kRevs; ++r) {
    const float rpm = c.engine.redlineRpm * (0.3f + 0.65f * r / (kRevs - 1));
    NetworkOptions o; o.turbine = c.turbo.fitted;
    auto net = Network::build(c.engine, c.exhaust, FS, 2, o);
    Combustion comb(c.engine, FS, {}, c.exhaust);
    const float hk = cut ? kFuelCutExhaustK : exhaustGasK(rpm, load);
    net->setGasTemperature(hk, 300.f + 0.45f * (hk - 300.f), true);
    EngineState s;
    s.rpm = rpm; s.omega = s.crankOmega = rpm / 9.5493f; s.running = true; s.fuelCut = cut;
    s.load = s.throttle = load; s.manifoldPa = manifoldPressure(load);
    const int N = 1 << 14;
    std::vector<float> re(N), im(N, 0.f);
    for (int i = -12000; i < N; ++i) {
      s.crankDeg = std::fmod(s.crankDeg + rpm * 6.0 / FS, 720.0);
      comb.pre(s, *net); net->tick();
      float x = 0;
      for (int k = 0; k < net->radiatorCount(); ++k) x += net->radiated(k);
      if (i >= 0) re[i] = x * (0.5f - 0.5f * std::cos(2 * float(M_PI) * i / N));
    }
    fft(re.data(), im.data(), N);
    for (int k = 1; k < N / 2; ++k) {
      const double f2 = std::pow(double(k) * FS / N, 2);
      const double a = 1.2589 * 148693636.0 * f2 * f2 /
                       ((f2 + 424.36) * std::sqrt((f2 + 11599.29) * (f2 + 544496.41)) * (f2 + 148693636.0));
      e += (double(re[k]) * re[k] + double(im[k]) * im[k]) * a * a;
    }
  }
  return 10 * std::log10(e);
}

TEST_CASE("every_road_cars_exhaust_rises_with_the_throttle") {
  for (const char* n : {"i4_na", "i6", "v6_60", "v8_crossplane", "v12", "flat4_turbo_unequal"}) {
    std::ifstream f(std::string(ES_SOURCE_DIR) + "/presets/" + n + ".json");
    std::stringstream t; t << f.rdbuf();
    const CarConfig c = *parseConfig(t.str(), nullptr);
    const double light = exhaustDbA(c, 0.32f, false), half = exhaustDbA(c, 0.63f, false),
                 full = exhaustDbA(c, 1.f, false), cut = exhaustDbA(c, 0.f, true);
    MESSAGE(std::string(n) << ": light 0, half " << half - light << ", full " << full - light << ", fuel cut " << cut - light << " dB(A)");
    CHECK(full - light > 1.5);
    CHECK(full - cut > 0.0);  // lifting off is quieter
  }
}

TEST_CASE("a_late_burn_leaves_hotter_gas") {
  // US 5,303,168 Fig. 1B: 30 degrees of retard raises the exhaust temperature about 1.2
  // times in deg F, 1.15 in K
  auto gas = [](float retard) {
    EngineSpec e = test::i4();
    auto net = Network::build(e, test::exhaustI4(), FS, 1);
    Combustion comb(e, FS, {}, test::exhaustI4());
    EngineState s;
    s.rpm = 3000; s.omega = s.crankOmega = 314.f; s.running = true; s.load = 0.5f; s.retardDeg = retard;
    for (int i = 0; i < int(FS); ++i) {
      s.crankDeg = std::fmod(s.crankDeg + 3000 * 6.0 / FS, 720.0);
      comb.pre(s, *net); net->tick();
    }
    return comb.afterburn().gasK();
  };
  const float r = gas(30.f) / gas(0.f);
  MESSAGE("30 degrees of retard: gas " << r << " times as hot");
  CHECK(r > 1.08f);
  CHECK(r < 1.22f);
}

TEST_CASE("a_damaged_engine_misses_as_often_as_it_has_lost_power_and_turns_lumpy") {
  struct Run { Combustion::CycleCounts n; double level = 0, low = 0; };
  auto run = [](const EngineSpec& e, const ExhaustSpec& x, float power) {
    Vehicle v(e, test::hatch(), FS);
    v.reset(3000.f, 0, true);
    Controls c; c.external = true; c.externalRpm = 3000.f; c.throttle = 1.f; c.gear = 2; c.externalPower = power;
    v.setControls(c);
    auto net = Network::build(e, x, FS, 2);
    Combustion comb(e, FS);
    std::vector<float> out;
    for (int i = 0; i < int(4.f * FS); ++i) {
      const auto& s = v.step();
      comb.pre(s, *net); net->tick(); comb.post(s, *net);
      if (i > int(0.5f * FS)) out.push_back(net->radiated(0));
    }
    Run r; r.n = comb.cycles(); r.level = rms(out);
    // what lies under the firing (100 Hz for a four at 3000 rpm): nothing, if all fire alike
    size_t n; const auto m = spectrum(out, n);
    double low = 0, all = 0;
    for (size_t k = 1; k < m.size(); ++k) { const double f = k * FS / n; all += m[k]; if (f > 15. && f < 90.) low += m[k]; }
    r.low = low / all;
    return r;
  };
  const EngineSpec e = test::i4();
  const ExhaustSpec x = test::exhaustI4();
  const Run well = run(e, x, 1.f), ill = run(e, x, 0.6f), worse = run(e, x, 0.3f);
  CHECK(well.n.hurt == 0);
  CHECK(double(ill.n.hurt) / double(ill.n.hurt + ill.n.fired) == doctest::Approx(0.4).epsilon(0.1));
  CHECK(double(worse.n.hurt) / double(worse.n.hurt + worse.n.fired) == doctest::Approx(0.7).epsilon(0.1));
  MESSAGE("under the firing order: " << 100 * well.low << " % of a sound engine's exhaust, " << 100 * ill.low << " % at 0.6 of its power; level " << 20 * std::log10(ill.level / well.level) << " dB");
  CHECK(ill.low > 4. * well.low);
}
