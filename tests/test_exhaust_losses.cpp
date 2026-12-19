// Exhaust loss mechanisms (DESIGN §5.5): absorption, junction (flow) losses,
// the high-frequency bypass through wide chambers.
#include <doctest/doctest.h>
#include "TestConfigs.h"
#include "es/Fft.h"
#include "es/Network.h"
#include "es/wg/Junction.h"
#include "es/wg/Pipe.h"
#include <cmath>
#include <vector>

using namespace es;

// |X(f)| in dB of a real signal at frequency f (zero-padded FFT).
static std::vector<float> magDb(const std::vector<float>& x, size_t& n) {
  n = 1; while (n < x.size() * 2) n <<= 1;
  std::vector<float> re(n, 0.f), im(n, 0.f);
  for (size_t i = 0; i < x.size(); ++i) re[i] = x[i];
  fft(re.data(), im.data(), n);
  std::vector<float> m(n / 2);
  for (size_t k = 0; k < n / 2; ++k) m[k] = 10.f * std::log10(re[k] * re[k] + im[k] * im[k] + 1e-30f);
  return m;
}
static float bandDb(const std::vector<float>& m, size_t n, float fs, float f0, float f1) {
  double s = 0; int c = 0;
  for (size_t k = size_t(f0 / fs * n); k <= size_t(f1 / fs * n); ++k) { s += std::pow(10.0, m[k] / 10.0); ++c; }
  return float(10.0 * std::log10(s / c));
}

TEST_CASE("absorption_attenuates_high_not_low") {
  const float fs = 96000;
  wg::Pipe p(0.5f, 0.05f, fs, 2048, 0.f);
  p.setAbsorption(20.f, 500.f);
  p.setTemperature(500.f, true);
  std::vector<float> out;
  for (int n = 0; n < 8192; ++n) { p.inA(n == 0 ? 1.f : 0.f); p.inB(0.f); p.tick(); out.push_back(p.outB()); }
  size_t N; auto m = magDb(out, N);
  CHECK(std::fabs(bandDb(m, N, fs, 30, 60)) < 0.6f);
  CHECK(bandDb(m, N, fs, 8000, 12000) < -17.f);
  CHECK(bandDb(m, N, fs, 8000, 12000) > -21.f);
}

TEST_CASE("absorption_keeps_low_tuning") {
  // closed-open pipe: the fundamental stays at c/4L within 15 cents
  const float fs = 96000, L = 1.0f, T = 500.f;
  wg::Pipe p(L, 0.05f, fs, 4096, 0.f);
  p.setAbsorption(15.f, 800.f);
  p.setTemperature(T, true);
  std::vector<float> out;
  for (int n = 0; n < int(fs); ++n) {
    float Y = p.Y(), pin = p.outA(), pout;
    float pj = wg::scatter(&Y, &pin, &pout, 1, n == 0 ? 1e-3f : 0.f, 0.f);
    p.inA(pout); p.inB(-p.outB()); p.tick();
    out.push_back(pj);
  }
  size_t N; auto m = magDb(out, N);
  const float f0 = wg::soundSpeed(T) / (4 * L);
  size_t best = size_t(0.7f * f0 / fs * N);
  for (size_t k = best; k < size_t(1.3f * f0 / fs * N); ++k) if (m[k] > m[best]) best = k;
  float f = best * fs / N;
  CHECK(std::fabs(1200.f * std::log2(f / f0)) < 15.f);
}

// Radiated output of the I4 test network: a steady flow (valve pressure flowP,
// ramped in over 0.2 s) and, if `impulse`, a click at t = 1 s on cylinder 0.
static std::vector<float> runI4(NetworkOptions o, float flowP, bool impulse, ExhaustSpec x = test::exhaustI4()) {
  auto net = Network::build(test::i4(), x, 48000, 2, o);
  net->setGasTemperature(800, 500, true);
  const float Yv = 0.2f * net->headerY(0);
  std::vector<float> out;
  for (int n = 0; n < 48000 * 2; ++n) {
    const float ramp = std::fmin(1.f, n / 9600.f);
    for (int c = 0; c < 4; ++c) net->setValve(c, Yv, flowP * ramp + (impulse && c == 0 && n == 48000 ? 2e5f : 0.f));
    net->tick();
    float r = 0; for (int k = 0; k < net->radiatorCount(); ++k) r += net->radiated(k);
    out.push_back(r);
  }
  return out;
}
// RMS of the click's response (with-click minus without-click) from t0 to t1 s after it.
static float clickTailDb(NetworkOptions o, float flowP, float t0, float t1, ExhaustSpec x = test::exhaustI4()) {
  auto a = runI4(o, flowP, true, x), b = runI4(o, flowP, false, x);
  double s = 0;
  for (int n = 48000 + int(t0 * 48000); n < 48000 + int(t1 * 48000); ++n) s += double(a[n] - b[n]) * (a[n] - b[n]);
  return float(10.0 * std::log10(s + 1e-30));
}

TEST_CASE("junction_loss_needs_flow") {
  NetworkOptions on, off;
  off.junctionLoss = false;
  on.absorption = off.absorption = false;
  on.bypass = off.bypass = false;
  // no mean flow: loss on and off ring alike (within 1 dB)
  CHECK(std::fabs(clickTailDb(on, 0.f, 0.05f, 0.4f) - clickTailDb(off, 0.f, 0.05f, 0.4f)) < 1.f);
  // with exhaust flow, the ring dies much faster
  CHECK(clickTailDb(on, 4e4f, 0.05f, 0.4f) < clickTailDb(off, 4e4f, 0.05f, 0.4f) - 6.f);
}

TEST_CASE("bypass_passes_high_through_chambers") {
  NetworkOptions on, off;
  off.bypass = false;
  on.junctionLoss = off.junctionLoss = false;
  on.absorption = off.absorption = false;
  auto rad = [&](NetworkOptions o) {
    auto net = Network::build(test::i4(), test::exhaustI4(), 48000, 2, o);
    net->setGasTemperature(800, 500, true);
    std::vector<float> out;
    for (int n = 0; n < 48000; ++n) {
      net->setValve(0, 1e-3f * net->headerY(0), n == 0 ? 1e5f : 0.f);
      net->tick();
      out.push_back(net->radiated(0));
    }
    return out;
  };
  size_t N1, N2;
  auto a = magDb(rad(on), N1), b = magDb(rad(off), N2);
  CHECK(bandDb(a, N1, 48000, 2500, 5000) > bandDb(b, N2, 48000, 2500, 5000) + 6.f);
  CHECK(std::fabs(bandDb(a, N1, 48000, 60, 160) - bandDb(b, N2, 48000, 60, 160)) < 3.f);
}

TEST_CASE("all_losses_passive_with_flow_removed") {
  for (auto& c : test::testConfigs()) {
    CAPTURE(c.name);
    auto net = Network::build(c.e, c.x, 48000, 2);
    net->setGasTemperature(800, 450, true);
    const float Yv = 0.2f * net->headerY(0);
    for (int n = 0; n < 24000; ++n) {
      for (int i = 0; i < c.e.cylinders; ++i) net->setValve(i, Yv, (n % 400 < 40) ? 1e5f : 0.f);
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
    CHECK(finite); CHECK(ok);
  }
}
