#include <doctest/doctest.h>
#include "es/Fft.h"
#include "es/wg/Pipe.h"
#include "es/wg/Junction.h"
#include <cmath>
#include <random>
#include <vector>

using namespace es;
using namespace es::wg;

// Lowest spectral peak above fMin, with parabolic interpolation (Hz).
static float lowestPeak(const std::vector<float>& x, float fs, float fMin, float fMax) {
  size_t n = 1; while (n < x.size() * 4) n <<= 1;
  std::vector<float> re(n, 0.f), im(n, 0.f);
  for (size_t i = 0; i < x.size(); ++i)
    re[i] = x[i] * (0.5f - 0.5f * std::cos(2 * float(M_PI) * i / (x.size() - 1)));
  fft(re.data(), im.data(), n);
  auto mag = [&](size_t k) { return std::log(re[k] * re[k] + im[k] * im[k] + 1e-30f); };
  size_t k0 = size_t(fMin / fs * n), k1 = size_t(fMax / fs * n), best = k0;
  for (size_t k = k0; k <= k1; ++k) if (mag(k) > mag(best)) best = k;
  float a = mag(best - 1), b = mag(best), c = mag(best + 1);
  float off = 0.5f * (a - c) / (a - 2 * b + c);
  return (best + off) * fs / n;
}

static float centsOff(float f, float ref) { return 1200.f * std::log2(f / ref); }

static void tuning(float tempK) {
  const float fs = 96000, L = 1.0f;
  Pipe p(L, 0.05f, fs, 4096, 1.0f);
  p.setTemperature(tempK, true);
  std::vector<float> out;
  for (int n = 0; n < int(fs * 2); ++n) {
    // end A closed (rigid) with an impulse of flow; end B ideal open (-1)
    float Y = p.Y();
    float pin = p.outA();
    float pout;
    float pj = scatter(&Y, &pin, &pout, 1, n == 0 ? 1e-3f : 0.f, 0.f);
    p.inA(pout);
    p.inB(-p.outB());
    p.tick();
    out.push_back(pj);
  }
  const float f0 = soundSpeed(tempK) / (4 * L);
  float f = lowestPeak(out, fs, f0 * 0.7f, f0 * 1.3f);
  CHECK(std::fabs(centsOff(f, f0)) < 10.f);
}

TEST_CASE("pipe_tuning_open_closed") {
  tuning(293.f);
  tuning(800.f);
}

TEST_CASE("area_step_coefficients") {
  float Y[2] = {1.f, 4.f};
  float in[2] = {1.f, 0.f}, out[2];
  scatter(Y, in, out, 2, 0, 0);
  CHECK(out[0] == doctest::Approx(-0.6f).epsilon(1e-4));
  CHECK(out[1] == doctest::Approx(0.4f).epsilon(1e-4));
}

TEST_CASE("valve_closed_is_rigid") {
  float Y = 2.f, in = 0.7f, out;
  scatter(&Y, &in, &out, 1, 0.f, 0.f);
  CHECK(out == doctest::Approx(0.7f));
}

// Random tree-ish network: pipes joined at junctions, ends closed or open.
struct RandomNet {
  std::vector<Pipe> pipes;
  struct Port { int pipe; bool endA; };
  std::vector<std::vector<Port>> junctions;
  std::vector<Port> closedEnds, openEnds;
  std::vector<OpenEnd> opens;
  RandomNet(unsigned seed, bool lossy, bool integerDelays) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> len(0.05f, 2.f), dia(0.02f, 0.12f);
    const float fs = 96000;
    for (int i = 0; i < 20; ++i) {
      float L = len(rng);
      if (integerDelays) L = std::round(L / soundSpeed(293.f) * fs) * soundSpeed(293.f) / fs;
      pipes.emplace_back(L, dia(rng), fs, 4096, lossy ? 1.f : 0.f);
      pipes.back().setTemperature(293.f, true);
    }
    // chain junctions: pipe i end B meets pipe i+1 end A, every 4th joins three
    for (int i = 0; i + 1 < 20; ++i) {
      std::vector<Port> j{{i, false}, {i + 1, true}};
      junctions.push_back(j);
    }
    closedEnds.push_back({0, true});
    if (lossy) { openEnds.push_back({19, false}); opens.emplace_back(0.03f, 96000.f, 343.f); }
    else closedEnds.push_back({19, false});
  }
  double energy() const { double e = 0; for (auto& p : pipes) e += p.energy(); return e; }
  void tick(float U) {
    for (size_t k = 0; k < junctions.size(); ++k) {
      auto& j = junctions[k];
      float Y[4], in[4], out[4];
      for (size_t m = 0; m < j.size(); ++m) {
        auto& p = pipes[j[m].pipe];
        Y[m] = p.Y(); in[m] = j[m].endA ? p.outA() : p.outB();
      }
      scatter(Y, in, out, (int)j.size(), k == 5 ? U : 0.f, 0.f);
      for (size_t m = 0; m < j.size(); ++m) {
        auto& p = pipes[j[m].pipe];
        if (j[m].endA) p.inA(out[m]); else p.inB(out[m]);
      }
    }
    for (auto& c : closedEnds) {
      auto& p = pipes[c.pipe];
      if (c.endA) p.inA(p.outA()); else p.inB(p.outB());
    }
    for (size_t i = 0; i < openEnds.size(); ++i) {
      auto& p = pipes[openEnds[i].pipe];
      p.inB(opens[i].process(p.outB(), p.Y()));
    }
    for (auto& p : pipes) p.tick();
  }
};

TEST_CASE("passivity_lossless_network_conserves") {
  RandomNet net(7, false, true);
  net.tick(1e-3f);
  for (int i = 0; i < 400; ++i) net.tick(0);  // let the impulse enter the lines
  double e0 = net.energy(), prev = e0;
  bool ok = true;
  for (int i = 0; i < 96000 * 2; ++i) {
    net.tick(0);
    double e = net.energy();
    if (e > prev * (1 + 1e-6) + 1e-30) ok = false;
    prev = e;
  }
  CHECK(ok);
  CHECK(prev > e0 * 0.999);  // lossless: nothing should leak either
}

TEST_CASE("passivity_lossy_network_decays") {
  RandomNet net(11, true, false);
  net.tick(1e-3f);
  for (int i = 0; i < 400; ++i) net.tick(0);
  double last = net.energy();
  bool ok = true, finite = true;
  for (int w = 0; w < 20; ++w) {
    for (int i = 0; i < 9600; ++i) net.tick(0);
    double e = net.energy();
    finite = finite && std::isfinite(e);
    if (e > last * 1.0001) ok = false;
    last = e;
  }
  CHECK(finite); CHECK(ok);
}

// A strong wave in a long closed pipe (DESIGN §5.6)
TEST_CASE("strong_waves_steepen_and_never_gain_energy") {
  const float fs = 96000;
  auto send = [&](float amp, bool finite, double* gain) {
    Pipe p(3.f, 0.05f, fs, 4096, 0.f);
    p.setFiniteAmplitude(finite);
    p.setTemperature(800.f, true);
    std::vector<float> out;
    double in = 0, got = 0;
    for (int n = 0; n < 12000; ++n) {
      // both signs: a crest and a trough of a 200 Hz tone, ten cycles
      const float x = n < 4800 ? amp * std::sin(2 * float(M_PI) * 200.f * n / fs) : 0.f;
      p.inA(x); p.inB(0.f); p.tick();
      out.push_back(p.outB());
      in += double(x) * x; got += double(p.outB()) * p.outB();
    }
    *gain = got / in;
    size_t N = 1 << 14; std::vector<float> re(N, 0.f), im(N, 0.f);
    std::copy(out.begin(), out.end(), re.begin());
    fft(re.data(), im.data(), N);
    auto level = [&](float f) { size_t k = size_t(f / fs * N + 0.5f); double e = 0; for (size_t q = k - 6; q <= k + 6; ++q) e += double(re[q]) * re[q] + double(im[q]) * im[q]; return e; };
    return 10 * std::log10(level(400.f) / level(200.f));
  };
  double g0, g1, g2, g3;
  const double lin = send(20000.f, false, &g0), weak = send(100.f, true, &g1), mid = send(5000.f, true, &g2), strong = send(40000.f, true, &g3);
  // second harmonic before the shock: B2/B1 = J2(2σ)/(2·J1(σ)) (Fubini), σ = β·ω·p·L/(γ·p0·c), β = (γ+1)/2
  const double sigma = 1.175 * 2 * M_PI * 200 * 5000 * 3 / (1.35 * 101325 * soundSpeed(800.f));
  // Bessel's own integral: Apple's library has no std::cyl_bessel_j
  auto bessel = [](int n, double x) {
    double s = 0;
    for (int k = 0; k < 200; ++k) { const double a = M_PI * (k + 0.5) / 200; s += std::cos(n * a - x * std::sin(a)); }
    return s / 200;
  };
  const double fubini = 20 * std::log10(bessel(2, 2 * sigma) / 2 / bessel(1, sigma));
  MESSAGE("2nd harmonic re the 1st: linear " << lin << ", 0.1 kPa " << weak << ", 5 kPa " << mid << " (Fubini " << fubini
          << "), 40 kPa " << strong << " dB; energy out/in " << g1 << " " << g2 << " " << g3);
  CHECK(weak == doctest::Approx(lin).epsilon(0.01));  // (the floor is the burst's own spectrum)
  CHECK(mid == doctest::Approx(fubini).epsilon(0.1));
  CHECK(strong > mid);
  for (double g : {g1, g2, g3}) CHECK(g < 1.0001);
  CHECK(g2 > 0.98);  // before the shock nothing is lost
  CHECK(g3 < 0.9);   // past it, the shock takes its share
}
