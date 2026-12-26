#include "DirectFit.h"
#include "es/Fft.h"
#include "es/Synth.h"
#include <algorithm>
#include <cmath>
#include <thread>

namespace es::render {
namespace {
constexpr float kFs = 48000.f, kGain = 1e-4f;  // (so small that the Synth's soft limit does nothing)

// the full model held at speeds and loads, heard from behind the car, scaled to 1 m
struct Bench {
  Synth synth{kFs, 2};
  Meters m;
  float metre = 1.f;
  std::vector<float> l = std::vector<float>(256), r = std::vector<float>(256);
  Bench(const CarConfig& cfg, int solo) {
    synth.setMasterGain(kGain);
    synth.setHeatLag(0.05f);
    if (solo >= 0) { LayerControl c; c.solo = true; synth.setLayer(solo, c); }
    synth.requestConfig(std::make_shared<const CarConfig>(cfg));
    synth.pollConfig();
    const auto net = Network::build(cfg.engine, cfg.exhaust, kFs, 2, {});
    const RadiatorTap t = net->tap(0);
    metre = std::sqrt((t.x + 5.f) * (t.x + 5.f) + t.y * t.y + (t.z - 1.2f) * (t.z - 1.2f)) * std::sqrt(2.f);
  }
  void hold(float rpm, float load, bool cut = false) {
    Controls c;
    c.forced = true; c.forcedRpm = rpm; c.forcedLoad = load; c.forcedCut = cut;
    synth.setControls(c);
  }
  // turn: the crank's angle at each sample, in cycles, counted on (it is read every 16 samples, and runs evenly between)
  std::vector<float> run(int n, std::vector<double>* turn = nullptr) {
    std::vector<float> out;
    out.reserve(size_t(n));
    double was = m.state.crankDeg / 720., base = 0.;
    while (n > 0) {
      const int k = std::min(n, turn ? 16 : 256);
      synth.process(l.data(), r.data(), k);
      while (synth.readMeters(m)) {}
      if (turn) {
        const double now = m.state.crankDeg / 720.;
        double step = now - was;
        if (step < -0.5) step += 1.;
        for (int i = 0; i < k; ++i) turn->push_back(base + was + step * double(i + 1) / k);
        if (now < was) base += 1.;
        was = now;
      }
      for (int i = 0; i < k; ++i) out.push_back(l[size_t(i)] / kGain * metre);
      n -= k;
    }
    return out;
  }
};

DirectNode measure(Bench& b, int perCycle, int cycles) {
  std::vector<double> turn;
  const std::vector<float> x = b.run(perCycle * (cycles + 1), &turn);
  const size_t n = x.size();
  DirectNode node;
  // The crank doesn't turn evenly: each firing is a little stronger or weaker than the last, and under load it runs several
  // degrees ahead and behind. So the sound is folded by its angle, not by time
  constexpr size_t M = 8192;
  std::vector<float> re(M, 0.f), im(M, 0.f);
  const double first = std::ceil(turn[1]);
  int whole = 0;
  size_t i = 1;
  for (; first + whole + 1. < turn[n - 3]; ++whole)
    for (size_t j = 0; j < M; ++j) {
      const double want = first + whole + double(j) / M;
      while (turn[i + 1] <= want) ++i;
      const float f = float((want - turn[i]) / (turn[i + 1] - turn[i]));
      const float p = x[i - 1], q = x[i], r = x[i + 1], s = x[i + 2];
      re[j] += q + 0.5f * f * (r - p + f * (2.f * p - 5.f * q + 4.f * r - s + f * (3.f * (q - r) + s - p)));
    }
  fft(re.data(), im.data(), M);
  const int top = std::min({1023, perCycle / 2 - 1, int(12000.f * float(perCycle) / kFs)});
  for (int k = 1; k <= top; ++k) node.order.push_back(std::complex<float>(re[size_t(k)], im[size_t(k)]) * (2.f / float(M * size_t(whole))));
  // (orders at the top that are 70 dB under the strongest are left out)
  float peak = 0;
  for (const auto& c : node.order) peak = std::max(peak, std::norm(c));
  while (!node.order.empty() && std::norm(node.order.back()) < 1e-7f * peak) node.order.pop_back();
  const int kept = int(node.order.size());
  std::fill(re.begin(), re.end(), 0.f);
  std::fill(im.begin(), im.end(), 0.f);
  for (int k = 1; k <= kept; ++k) {
    const std::complex<float> c = node.order[size_t(k - 1)] * (0.5f * float(M));
    re[size_t(k)] = c.real(); im[size_t(k)] = c.imag();
    re[M - size_t(k)] = c.real(); im[M - size_t(k)] = -c.imag();
  }
  fft(re.data(), im.data(), M, true);
  // how far ahead or behind it runs, and how much of that is left a cycle later
  std::vector<double> off;
  for (size_t at = 0; at < n; at += size_t(perCycle)) off.push_back(turn[at] - double(at) / perCycle);
  double mean = 0, var = 0, next = 0;
  for (double o : off) mean += o / double(off.size());
  for (size_t k = 0; k < off.size(); ++k) { var += (off[k] - mean) * (off[k] - mean); if (k) next += (off[k] - mean) * (off[k - 1] - mean); }
  node.wander = float(std::sqrt(var / double(off.size())));
  node.wanderKeep = var > 1e-12 ? float(std::clamp(next / var, 0., 0.95)) : 0.f;
  // what does not repeat. (the mean of few cycles holds a share of the noise: allowed for)
  const float share = float(whole) / float(whole - 1);
  std::vector<float> rest(n);
  for (size_t k = 0; k < n; ++k) {
    const double p = (turn[k] - std::floor(turn[k])) * double(M);
    const size_t a = size_t(p) & (M - 1);
    rest[k] = x[k] - (re[a] + (re[(a + 1) & (M - 1)] - re[a]) * float(p - std::floor(p)));
  }
  constexpr size_t N = 4096;
  std::vector<double> power(N / 2, 0.);
  int frames = 0;
  re.assign(N, 0.f);
  im.assign(N, 0.f);
  for (size_t at = 0; at + N <= n; at += N / 2, ++frames) {
    for (size_t i = 0; i < N; ++i) { re[i] = rest[at + i] * float(0.5 - 0.5 * std::cos(2. * M_PI * double(i) / N)); im[i] = 0.f; }
    fft(re.data(), im.data(), N);
    for (size_t k = 0; k < N / 2; ++k) power[k] += double(re[k]) * re[k] + double(im[k]) * im[k];
  }
  for (int b2 = 0; b2 < kDirectBands && frames > 0; ++b2) {
    const float lo = directBandHz(b2) * 0.8909f, hi = directBandHz(b2) * 1.1225f;
    double e = 0;
    for (size_t k = 1; k < N / 2; ++k) { const float f = float(k) * kFs / N; if (f >= lo && f < hi) e += power[k]; }
    // (one-sided power through a Hann window, whose mean square is 3/8)
    node.noise[size_t(b2)] = float(std::sqrt(2. * share * e / frames / (double(N) * N * 0.375)));
  }
  // how it swells through the cycle, from what of it is above 500 Hz
  std::array<double, kDirectGate> g{};
  std::array<int, kDirectGate> cnt{};
  double lp = 0, all = 0;
  const double a = std::exp(-2. * M_PI * 500. / kFs);
  for (size_t i = 0; i < n; ++i) {
    lp = (1. - a) * rest[i] + a * lp;
    const double h = rest[i] - lp;
    const double p = turn[i] - std::floor(turn[i]);
    const size_t j = std::min(size_t(p * kDirectGate), size_t(kDirectGate - 1));
    g[j] += h * h; ++cnt[j]; all += h * h;
  }
  for (size_t j = 0; j < g.size(); ++j)
    node.gate[j] = all > 0. && cnt[j] ? float(std::sqrt(g[j] / cnt[j] / (all / double(n)))) : 1.f;
  return node;
}
}  // namespace

std::vector<float> steadyFull(const CarConfig& cfg, float rpm, float load, float seconds, double* crankEnd, int solo, bool cut) {
  Bench b(cfg, solo);
  b.hold(rpm, load, cut);
  b.run(int(3.f * kFs));
  std::vector<float> x = b.run(int(seconds * kFs));
  if (crankEnd) *crankEnd = b.m.state.crankDeg;
  return x;
}

DirectTable fitDirect(const CarConfig& cfg, const DirectFitOptions& o) {
  DirectTable t;
  const float lo = std::max(0.85f * cfg.engine.idleRpm, 0.04f * cfg.engine.redlineRpm), hi = 0.99f * cfg.engine.redlineRpm;
  // speeds at whole numbers of samples a cycle, each a fixed step above the last
  std::vector<int> per;
  for (int i = 0; i < o.speeds; ++i) {
    const float rpm = lo * std::pow(hi / lo, float(i) / float(o.speeds - 1));
    const int n = int(std::lround(kFs * 120.f / rpm));
    if (per.empty() || n < per.back()) per.push_back(n);
  }
  for (int n : per) t.rpm.push_back(kFs * 120.f / float(n));
  t.load = {0.f, 0.25f, 0.32f, 0.4f, 0.65f, 1.f};  // (closest where the flow through the valve turns round)
  if (cfg.turbo.fitted) t.load.push_back(1.f + cfg.turbo.wastegateBoostPa / 101325.f);
  t.node.resize(t.load.size() * t.rpm.size());
  // (a road car's box closes the throttle to shift, and its engine meets the limiter with only the player at the wheel)
  if (cfg.engine.fuel.heldShift) t.held.resize(t.rpm.size());
  const size_t rows = t.load.size() + (t.held.empty() ? 0 : 1);
  auto node = [&](size_t l, size_t i) -> DirectNode& { return l < t.load.size() ? t.node[l * t.rpm.size() + i] : t.held[i]; };
  auto row = [&](size_t l) {
    Bench b(cfg, o.soloLayer);
    for (size_t i = 0; i < per.size(); ++i) {
      b.hold(t.rpm[i], t.load[std::min(l, t.load.size() - 1)], l >= t.load.size());
      b.run(int((i == 0 ? 3.f : 0.5f) * kFs));
      node(l, i) = measure(b, per[i], std::max(o.cycles, int(0.4f * kFs / float(per[i]))));
    }
  };
  std::vector<std::thread> run;
  for (size_t l = 0; l < rows; l += 4) {
    for (size_t j = l; j < std::min(l + 4, rows); ++j) run.emplace_back(row, j);
    for (auto& th : run) th.join();
    run.clear();
  }
  // The sound's way down the pipes and to the ear turns each order's phase with speed, so that two speeds next to each other
  // would blend wrongly. One delay for the whole table undoes most of it: the one at which neighbours agree best
  double best = -1., tau = 0.;
  for (double d = 0.; d < 0.060; d += 0.0001) {
    double sum = 0;
    for (size_t l = 0; l < t.load.size(); ++l)
      for (size_t i = 1; i < t.rpm.size(); ++i) {
        const auto &a = t.at(l, i - 1).order, &c = t.at(l, i).order;
        std::complex<double> s{0., 0.};
        const double df = (t.rpm[i] - t.rpm[i - 1]) / 120.;
        for (size_t k = 0; k < std::min({a.size(), c.size(), size_t(200)}); ++k)
          s += std::complex<double>(std::conj(a[k]) * c[k]) * std::polar(1., 2. * M_PI * double(k + 1) * df * d);
        sum += s.real();
      }
    if (sum > best) { best = sum; tau = d; }
  }
  for (size_t l = 0; l < rows; ++l)
    for (size_t i = 0; i < t.rpm.size(); ++i) {
      auto& ord = node(l, i).order;
      for (size_t k = 0; k < ord.size(); ++k) ord[k] *= std::complex<float>(std::polar(1., 2. * M_PI * double(k + 1) * t.rpm[i] / 120. * tau));
    }
  return t;
}

}  // namespace es::render
