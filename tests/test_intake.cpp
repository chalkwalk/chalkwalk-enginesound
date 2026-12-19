// Intake layer (DESIGN §6.2).
#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/Fft.h"
#include "es/IntakeSpec.h"
#include "es/Network.h"
#include "es/PresetIO.h"
#include "es/Synth.h"
#include <cmath>
#include <vector>

using namespace es;
static constexpr float FS = 48000.f;

TEST_CASE("intake_networks_build_and_stay_passive") {
  for (auto& c : test::testConfigs()) {
    CAPTURE(c.name);
    const IntakeSpec in = defaultIntake(c.e);
    for (float R : {0.f, 1e7f}) {
      auto net = Network::buildIntake(c.e, in, FS, 2);
      REQUIRE(net);
      CHECK(net->radiatorCount() == 1);
      net->setGasTemperature(330, 300, true);
      net->setControlResistance(R);
      const float Yv = 0.2f * net->headerY(0);
      for (int n = 0; n < 9600; ++n) {
        for (int i = 0; i < c.e.cylinders; ++i) net->setValve(i, Yv, (n % 300 < 30) ? -3e4f : 0.f);
        net->tick();
      }
      for (int i = 0; i < c.e.cylinders; ++i) net->setValve(i, 0, 0);
      double last = net->energy();
      bool ok = true, finite = true;
      for (int w = 0; w < 10; ++w) {
        for (int i = 0; i < 4800; ++i) net->tick();
        double e = net->energy();
        finite = finite && std::isfinite(e);
        if (e > last * 1.0001 + 1e-30) ok = false;
        last = e;
      }
      CAPTURE(R);
      CHECK(finite); CHECK(ok);
    }
  }
}

// Solo intake layer through the Synth, at the engine-bay listener.
static std::vector<float> intakeSolo(float rpm, float load, float seconds = 1.5f) {
  Synth s(FS);
  s.requestConfig(test::config(test::i4(), test::exhaustI4())); s.pollConfig();
  Controls c; c.forced = true; c.forcedRpm = rpm; c.forcedLoad = load;
  s.setControls(c);
  s.setListener(ListenerPos::EngineBay);
  s.setMasterGain(0.05f);  // keep the output clip linear
  LayerControl solo; solo.solo = true;
  s.setLayer(2, solo);
  std::vector<float> L;
  const int n = int(seconds * FS);
  std::vector<float> l(256), r(256);
  for (int i = 0; i < n; i += 256) { s.process(l.data(), r.data(), 256); L.insert(L.end(), l.begin(), l.end()); }
  L.erase(L.begin(), L.begin() + int(0.7f * FS));
  return L;
}
static std::vector<float> spectrum(const std::vector<float>& x, size_t& n) {
  n = 1; while (n < x.size()) n <<= 1;
  std::vector<float> re(n, 0.f), im(n, 0.f);
  for (size_t i = 0; i < x.size(); ++i) re[i] = x[i] * (0.5f - 0.5f * std::cos(2 * float(M_PI) * i / (x.size() - 1)));
  fft(re.data(), im.data(), n);
  std::vector<float> p(n / 2);
  for (size_t k = 0; k < n / 2; ++k) p[k] = re[k] * re[k] + im[k] * im[k];
  return p;
}
static float band(const std::vector<float>& p, size_t n, float f0, float f1) {
  double s = 0; for (size_t k = size_t(f0 / FS * n); k <= size_t(f1 / FS * n); ++k) s += p[k];
  return float(10 * std::log10(s + 1e-30));
}

TEST_CASE("intake_roar_rises_with_throttle") {
  size_t n1, n2;
  auto wot = spectrum(intakeSolo(3000, 1.f), n1), part = spectrum(intakeSolo(3000, 0.25f), n2);
  CHECK(band(wot, n1, 50, 1000) > band(part, n2, 50, 1000) + 10.f);
}

TEST_CASE("part_throttle_hiss") {
  size_t n1, n2;
  auto wot = spectrum(intakeSolo(3000, 1.f), n1), part = spectrum(intakeSolo(3000, 0.3f), n2);
  const float hissPart = band(part, n2, 2000, 8000) - band(part, n2, 100, 1000);
  const float hissWot = band(wot, n1, 2000, 8000) - band(wot, n1, 100, 1000);
  CHECK(hissPart > hissWot + 6.f);
}

TEST_CASE("intake_carries_firing_orders") {
  // I4 at 3000 rpm: firing at 100 Hz; its harmonics stand above the half orders
  size_t n;
  auto p = spectrum(intakeSolo(3000, 1.f), n);
  double on = 0, off = 0;
  for (int k = 1; k <= 4; ++k) {
    on += std::pow(10.0, band(p, n, 100.f * k - 3, 100.f * k + 3) / 10);
    off += std::pow(10.0, band(p, n, 100.f * k + 47, 100.f * k + 53) / 10);
  }
  CHECK(10 * std::log10(on / off) > 6.0);
}

TEST_CASE("intake_carries_no_mean_flow") {
  // the cycle-mean intake flow is returned at the valves: the network holds no
  // drifting static pressure, so the radiated signal has no slow offset
  auto x = intakeSolo(3000, 1.f, 3.f);
  double m = 0, e = 0;
  for (float v : x) { m += v; e += double(v) * v; }
  m /= x.size(); e = std::sqrt(e / x.size());
  CHECK(e > 0.0);
  CHECK(std::fabs(m) < 0.05 * e);
}

TEST_CASE("intake_defaults_scale_and_round_trip") {
  const auto small = defaultIntake(test::single()), big = defaultIntake(test::v8cross());
  CHECK(big.plenumVolume > small.plenumVolume);
  CHECK(big.runner.diameter > 0.f);
  // presets without an intake section get the defaults; serialising writes one
  CarConfig c; c.engine = test::i4(); c.exhaust = test::exhaustI4(); c.intake = defaultIntake(c.engine);
  c.intake.airboxVolume = 0.0123f;
  std::string err;
  auto again = parseConfig(serializeConfig(c), &err);
  REQUIRE_MESSAGE(again, err);
  CHECK(again->intake.airboxVolume == doctest::Approx(0.0123f));
}

TEST_CASE("intake_layer_registered") {
  CHECK(Synth::layerCount() >= 3);
  CHECK(std::string(Synth::layerName(2)) == "intake");
}
