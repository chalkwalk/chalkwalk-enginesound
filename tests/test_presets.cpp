#include <doctest/doctest.h>
#include "es/Network.h"
#include "es/PresetIO.h"
#include <filesystem>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cmath>

using namespace es;
namespace fs = std::filesystem;

static std::vector<fs::path> presetFiles() {
  std::vector<fs::path> v;
  for (auto& e : fs::directory_iterator(fs::path(ES_SOURCE_DIR) / "presets"))
    if (e.path().extension() == ".json") v.push_back(e.path());
  return v;
}
static std::string slurp(const fs::path& p) { std::ifstream f(p); std::stringstream s; s << f.rdbuf(); return s.str(); }

TEST_CASE("round_trip") {
  auto files = presetFiles();
  CHECK(files.size() == 11);
  for (auto& p : files) {
    CAPTURE(p.string());
    std::string err;
    auto c = parseConfig(slurp(p), &err);
    REQUIRE_MESSAGE(c, err);
    auto again = parseConfig(serializeConfig(*c), &err);
    REQUIRE(again);
    CHECK(serializeConfig(*again) == serializeConfig(*c));
  }
}

TEST_CASE("builds_every_preset_file") {
  for (auto& p : presetFiles()) {
    CAPTURE(p.string());
    auto c = parseConfig(slurp(p), nullptr);
    REQUIRE(c);
    auto net = Network::build(c->engine, c->exhaust, 48000, 2);
    CHECK(net->radiatorCount() == c->exhaust.outlets);
    CHECK(net->clampedPipes() == 0);
  }
}

TEST_CASE("rejects_bad_json") {
  std::string err;
  CHECK_FALSE(parseConfig("{not json", &err));
  CHECK(!err.empty());
  err.clear();
  CHECK_FALSE(parseConfig(R"({"engine":{"crankPinDeg":[0],"firingOrder":[1]}})", &err));
  CHECK(err.find("cylinders") != std::string::npos);
  err.clear();
  CHECK_FALSE(parseConfig(R"({"engine":{"cylinders":4,"crankPinDeg":[0,180,180,0],"firingOrder":[1,3,4]}})", &err));
  CHECK(err.find("one entry per cylinder") != std::string::npos);
  err.clear();
  CHECK_FALSE(parseConfig(R"({"engine":{"cylinders":4,"crankPinDeg":[0,180,180,0],"firingOrder":[1,4,2,3]}})", &err));
  CHECK(err.find("cannot be realised") != std::string::npos);
}

TEST_CASE("preset_firing_patterns") {
  auto gaps = [](const std::string& name) {
    auto c = parseConfig(slurp(fs::path(ES_SOURCE_DIR) / "presets" / (name + ".json")), nullptr);
    REQUIRE(c);
    auto a = firingAngles(c->engine);
    std::vector<float> t(a); std::sort(t.begin(), t.end());
    std::vector<float> g;
    for (size_t i = 0; i < t.size(); ++i) g.push_back(std::fmod(t[(i + 1) % t.size()] - t[i] + 720.f, 720.f));
    std::sort(g.begin(), g.end());
    return g;
  };
  for (float g : gaps("i6")) CHECK(g == doctest::Approx(120));
  for (float g : gaps("v6_60")) CHECK(g == doctest::Approx(120));
  for (float g : gaps("v12")) CHECK(g == doctest::Approx(60));
  for (float g : gaps("v8_crossplane")) CHECK(g == doctest::Approx(90));
  auto vt = gaps("vtwin");
  CHECK(vt[0] == doctest::Approx(315)); CHECK(vt[1] == doctest::Approx(405));
}

TEST_CASE("formula_v10_fires_evenly_bank_by_bank") {
  auto c = parseConfig(slurp(fs::path(ES_SOURCE_DIR) / "presets" / "formula_v10.json"), nullptr);
  REQUIRE(c);
  const auto a = firingAngles(c->engine);
  REQUIRE(a.size() == 10);
  std::vector<float> t(a);
  std::sort(t.begin(), t.end());
  for (size_t i = 0; i < t.size(); ++i) CHECK(std::fmod(t[(i + 1) % 10] - t[i] + 720.f, 720.f) == doctest::Approx(72));
  // the banks alternate, so each bank's collector takes a pulse every 144 degrees
  for (int k = 0; k < 10; ++k) {
    const int cyl = c->engine.firingOrder[size_t(k)] - 1, next = c->engine.firingOrder[size_t((k + 1) % 10)] - 1;
    CHECK(c->engine.bank[size_t(cyl)] != c->engine.bank[size_t(next)]);
  }
  CHECK(displacement(c->engine) == doctest::Approx(2.997e-3).epsilon(0.002));
}
