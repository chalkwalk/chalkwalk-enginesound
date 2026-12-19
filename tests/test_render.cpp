#include <doctest/doctest.h>
#include "Render.h"
#include "TestConfigs.h"
#include "es/io/Wav.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <vector>

using namespace es;
namespace fs = std::filesystem;

TEST_CASE("wav_reader_handles_formats") {
  const auto dir = fs::temp_directory_path() / "es_wav_test";
  fs::create_directories(dir);
  auto sine = [](int rate, float secs) {
    std::vector<float> x(size_t(rate * secs) * 2);
    for (size_t i = 0; i < x.size() / 2; ++i) x[2 * i] = x[2 * i + 1] = 0.5f * std::sin(2 * M_PI * 440 * i / rate);
    return x;
  };
  auto a = sine(44100, 1), b = sine(96000, 1), c = sine(48000, 1);
  REQUIRE(wav::writePcm((dir / "a.wav").string(), a.data(), a.size() / 2, 2, 44100, 16));
  REQUIRE(wav::writePcm((dir / "b.wav").string(), b.data(), b.size() / 2, 2, 96000, 24));
  REQUIRE(wav::writeFloat((dir / "c.wav").string(), c.data(), c.size() / 2, 2, 48000));
  for (const char* n : {"a.wav", "b.wav", "c.wav"}) {
    CAPTURE(n);
    std::string err;
    auto w = wav::read((dir / n).string(), &err);
    REQUIRE_MESSAGE(w, err);
    CHECK(std::abs(int(w->samples.size()) - 48000) <= 2);
    double e = 0; for (size_t i = 1000; i < 47000; ++i) e += w->samples[i] * w->samples[i];
    CHECK(std::sqrt(e / 46000) == doctest::Approx(0.5 / std::sqrt(2)).epsilon(0.02));
  }
  { std::ofstream(dir / "empty.wav", std::ios::binary); }
  { std::ofstream(dir / "text.wav") << "hello, I am not audio"; }
  std::string err;
  CHECK_FALSE(wav::read((dir / "empty.wav").string(), &err)); CHECK(!err.empty());
  CHECK_FALSE(wav::read((dir / "text.wav").string(), &err));
  CHECK_FALSE(wav::read((dir / "missing.wav").string(), &err));
  fs::remove_all(dir);
}

TEST_CASE("render_produces_audio") {
  render::Drive d;
  std::string err;
  REQUIRE(render::parseDrive(R"({"duration":2,"events":[{"t":0,"throttle":0},{"t":0.5,"throttle":1},{"t":1.0,"throttle":0}]})", d, &err));
  auto cfg = test::config(test::i4(), test::exhaustI4());
  render::Options o; o.wantCsv = true;
  auto r = render::run(*cfg, d, nullptr, o);
  REQUIRE(r.stereo.size() > 48000 * 3);
  double e = 0; bool finite = true;
  for (float v : r.stereo) { e += v * v; finite = finite && std::isfinite(v); }
  CHECK(finite);
  CHECK(e > 0);
  int rows = 0; for (char ch : r.csv) rows += ch == '\n';
  CHECK(std::abs((rows - 1) - 200) <= 2);  // one row per 10 ms
}
