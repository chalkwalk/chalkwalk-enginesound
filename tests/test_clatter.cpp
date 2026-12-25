#include <doctest/doctest.h>
#include "es/Clatter.h"
#include <cmath>
#include <vector>
using namespace es;

// pieces of cars landing (DESIGN 6.12)
namespace {
struct Heard { float peakL = 0, peakR = 0; int first = -1; double late = 0, early = 0; };
Heard hear(const Landing& l, int blocks = 400) {
  Clatter c(48000.f);
  Landings s;
  std::vector<float> L(256, 0.f), R(256, 0.f);
  c.process(s, L.data(), R.data(), 256);
  s.recent[0] = l;
  s.count = 1;
  Heard h;
  for (int b = 0; b < blocks; ++b) {
    std::fill(L.begin(), L.end(), 0.f); std::fill(R.begin(), R.end(), 0.f);
    c.process(s, L.data(), R.data(), 256);
    for (int i = 0; i < 256; ++i) {
      if (h.first < 0 && std::fabs(L[size_t(i)]) + std::fabs(R[size_t(i)]) > 1e-5f) h.first = 256 * b + i;
      h.peakL = std::max(h.peakL, std::fabs(L[size_t(i)])); h.peakR = std::max(h.peakR, std::fabs(R[size_t(i)]));
      (b < 8 ? h.early : h.late) += double(L[size_t(i)]) * L[size_t(i)];
    }
  }
  return h;
}
Landing shard(float x, float y, float speed) { Landing l; l.x = x; l.y = y; l.length = 0.15f; l.width = 0.09f; l.thick = 0.006f; l.speed = speed; return l; }
}  // namespace

TEST_CASE("a landed piece rings as the plate it is") {
  const Clatter::Ring a = Clatter::ring(shard(3, 0, 4)), big = [] { Landing l = shard(3, 0, 4); l.length *= 2; l.width *= 2; return Clatter::ring(l); }();
  for (int i = 0; i < Clatter::kTones; ++i) CHECK(a.hz[i] == doctest::Approx(4.f * big.hz[i]));  // half the size, four times the pitch
  CHECK(a.hz[0] == doctest::Approx(1.028f * 0.006f * 1500.f / (0.15f * 0.15f)));
  float most = 0; for (float p : a.pa) most += p;
  MESSAGE("a 15 cm shard landing at 4 m/s: up to " << 20 * std::log10(most / 20e-6f) << " dB at 1 m; tones from " << a.hz[0] << " Hz");
  CHECK(most > 0.05f);  // more than speech
  CHECK(most < 60.f);   // less than a gunshot
  // the sound carries off a small part of the blow's energy: each tone's power at 1 m over the half space, for as long as it rings
  double joules = 0;
  for (int i = 0; i < Clatter::kTones; ++i) joules += a.pa[i] * a.pa[i] / 2 / 415. * 6.2832 / (2. * a.decay[i]);
  const double blow = 0.5 * (0.15 * 0.09 * 0.006 * 1000.) / 7. * 16.;
  MESSAGE("of the blow's " << 1e3 * blow << " mJ, " << 100 * joules / blow << " % is sound");
  CHECK(joules < 0.05 * blow);
}

TEST_CASE("a landed wing gives away less sound than the blow holds, and soon stops") {
  Landing l; l.x = 3; l.length = 1.4f; l.width = 0.35f; l.thick = 0.03f; l.speed = 4.f;
  const Clatter::Ring w = Clatter::ring(l);
  double joules = 0;
  float slow = 1e9f;
  for (int i = 0; i < Clatter::kTones; ++i) {
    if (w.pa[i] <= 0.f) continue;
    joules += w.pa[i] * w.pa[i] / 2 / 415. * 6.2832 / (2. * w.decay[i]);
    slow = std::min(slow, w.decay[i]);
  }
  const double blow = 0.5 * (1.4 * 0.35 * 0.03 * 200.) / 7. * 16.;
  MESSAGE("a wing: " << 100 * joules / blow << " % of the blow is sound; the slowest tone falls 60 dB in " << 6.9 / slow << " s");
  CHECK(joules < 0.5 * blow);
  CHECK(6.9f / slow < 3.f);
}

TEST_CASE("landings are heard where they are, once, and die away") {
  const Heard h = hear(shard(0, 6, 4)), far = hear(shard(0, 24, 4)), slow = hear(shard(0, 6, 1)), right = hear(shard(0, -6, 4));
  CHECK(h.first == doctest::Approx(6.f / 343.f * 48000.f).epsilon(0.05));  // the air's delay
  CHECK(h.peakL > 1.5f * h.peakR);
  CHECK(right.peakR == doctest::Approx(h.peakL).epsilon(0.02));
  CHECK(h.peakL / far.peakL == doctest::Approx(4.f).epsilon(0.05));
  CHECK(h.peakL / slow.peakL == doctest::Approx(4.f).epsilon(0.05));
  CHECK(h.late < 0.05 * h.early);
  Landing grass = shard(0, 6, 4); grass.soft = true;
  CHECK(hear(grass).peakL < 0.3f * h.peakL);
  // a new game's count, back at nothing, sounds nothing
  Clatter c(48000.f);
  Landings s; s.count = 9; for (Landing& l : s.recent) l = shard(0, 6, 4);
  std::vector<float> L(256, 0.f), R(256, 0.f);
  c.process(s, L.data(), R.data(), 256);
  s.count = 0;
  for (int b = 0; b < 40; ++b) c.process(s, L.data(), R.data(), 256);
  for (float v : L) CHECK(v == 0.f);
}

TEST_CASE("a landed board slaps loudly, as no more than a hundredth of its fall, and is low") {
  Landing b; b.x = 5; b.length = 1.6f; b.width = 1.2f; b.thick = 0.004f; b.speed = 5.f; b.board = true;
  const Clatter::Ring r = Clatter::ring(b);
  double joules = 0, most = 0, low = 0, all = 0;
  for (int i = 0; i < Clatter::kTones; ++i) {
    const double e = r.pa[i] * r.pa[i] / 2 / 415. * 6.2832 / (2. * r.decay[i]);
    joules += e; most += r.pa[i]; all += e;
    if (r.hz[i] < 1000.f) low += e;
  }
  const double fall = Clatter::kilos(b) * 25. / 6.;
  MESSAGE("a board landing: at most " << 20 * std::log10(most / 20e-6) << " dB at 1 m, tones " << r.hz[0] << " to " << r.hz[5] << " Hz, " << 100 * low / all << " % below 1 kHz");
  CHECK(joules == doctest::Approx(0.01 * fall).epsilon(0.02));
  CHECK(20 * std::log10(most / 20e-6) < 140.);
  CHECK(r.hz[0] > 40.f);
  Landing grass = b; grass.soft = true;
  CHECK(hear(grass).peakL < hear(b).peakL);
}

TEST_CASE("a sliding piece is heard as long as it slides, more the faster, and where it is") {
  auto drag = [](Landing l, float sec, double* after = nullptr) {
    Clatter c(48000.f);
    Landings s; s.sliding = 1; s.slide[0] = {l, 7};
    std::vector<float> L(256), R(256);
    double el = 0, er = 0;
    int n = 0;
    for (int b = 0; b < int(sec * 187.5f); ++b) {
      std::fill(L.begin(), L.end(), 0.f); std::fill(R.begin(), R.end(), 0.f);
      c.process(s, L.data(), R.data(), 256);
      if (b < 40) continue;
      for (int i = 0; i < 256; ++i) { el += double(L[size_t(i)]) * L[size_t(i)]; er += double(R[size_t(i)]) * R[size_t(i)]; ++n; }
    }
    s.sliding = 0;
    double end = 0;
    for (int b = 0; b < 100; ++b) {
      std::fill(L.begin(), L.end(), 0.f); std::fill(R.begin(), R.end(), 0.f);
      c.process(s, L.data(), R.data(), 256);
      if (b >= 95) for (float v : L) end += double(v) * v;
    }
    if (after) *after = end;
    return std::make_pair(std::sqrt(el / n), std::sqrt(er / n));
  };
  double after = 1;
  const auto slow = drag(shard(4, 0, 5), 2.f, &after), fast = drag(shard(4, 0, 10), 2.f), left = drag(shard(0, 4, 10), 2.f), right = drag(shard(0, -4, 10), 2.f), far = drag(shard(16, 0, 10), 2.f);
  CHECK(after == 0.);
  CHECK(fast.first / slow.first == doctest::Approx(std::pow(2.f, 0.85f)).epsilon(0.12));
  CHECK(left.first > 1.3 * left.second);
  CHECK(right.second > 1.3 * right.first);
  CHECK(fast.first / far.first == doctest::Approx(4.).epsilon(0.12));
  CHECK(fast.first == doctest::Approx(Clatter::scrape(shard(4, 0, 10)) / 4. * std::sqrt(0.5)).epsilon(0.35));
  Landing b; b.x = 1; b.length = 1.6f; b.width = 1.2f; b.thick = 0.004f; b.speed = 10.f; b.board = true;
  Landing w = b; w.board = false; w.length = 1.4f; w.width = 0.35f; w.thick = 0.03f;
  auto dB = [](double p) { return 20 * std::log10(p / 20e-6); };
  MESSAGE("sliding at 10 m/s, 1 m off: a 15 cm shard " << dB(Clatter::scrape(shard(1, 0, 10))) << " dB, a wing " << dB(Clatter::scrape(w)) << ", a board " << dB(Clatter::scrape(b)));
}
