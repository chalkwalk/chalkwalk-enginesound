#pragma once
#include "es/EngineSpec.h"
#include "es/Vehicle.h"
#include <cmath>
#include <vector>

namespace es::test {
inline EngineSpec i4() {
  EngineSpec e;
  e.layout = Layout::Inline; e.cylinders = 4; e.crankPinDeg = {0, 180, 180, 0};
  e.bank = {0, 0, 0, 0}; e.firingOrder = {1, 3, 4, 2};
  e.bore = 0.086f; e.stroke = 0.086f; e.conRod = 0.145f; e.compressionRatio = 10.5f;
  e.redlineRpm = 7000; e.idleRpm = 850; e.inertia = 0.15f;
  return e;
}
inline CarSpec hatch() {
  CarSpec c;
  c.gearRatios = {3.6f, 2.1f, 1.4f, 1.0f, 0.8f}; c.finalDrive = 4.1f;
  c.wheelRadius = 0.31f; c.mass = 1250; c.cdA = 0.65f; c.rollCoeff = 0.012f;
  c.brakeTorqueMax = 3000;
  return c;
}
}  // namespace es::test

#include "es/ExhaustSpec.h"
namespace es::test {
inline ExhaustSpec exhaustI4() {
  ExhaustSpec x;
  x.headers.assign(4, {0.40f, 0.040f});
  x.collector = Collector::FourTwoOne;
  x.secondary = {0.35f, 0.048f}; x.cat = true; x.catBody = {0.15f, 0.11f};
  x.midPipe = {1.6f, 0.050f}; x.resonator = true; x.muffler = Muffler::Chambered;
  x.mufflerVolume = 0.018f; x.mufflerLength = 0.45f; x.outlets = 1; x.tailpipe = {0.5f, 0.050f};
  return x;
}
inline EngineSpec flat4() {
  EngineSpec e = i4();
  e.layout = Layout::Flat; e.bankAngleDeg = 180; e.crankPinDeg = {0, 180, 180, 0};
  e.bank = {0, 1, 0, 1}; e.firingOrder = {1, 3, 2, 4}; e.bore = 0.0995f; e.stroke = 0.079f;
  return e;
}
inline ExhaustSpec exhaustFlat4Unequal() {
  ExhaustSpec x = exhaustI4();
  x.headers = {{0.45f, 0.040f}, {0.80f, 0.040f}, {0.45f, 0.040f}, {0.80f, 0.040f}};
  x.collector = Collector::FourIntoOne;
  return x;
}
inline EngineSpec v8cross() {
  EngineSpec e = i4();
  e.layout = Layout::V; e.cylinders = 8; e.bankAngleDeg = 90;
  e.crankPinDeg = {0, 0, 90, 90, 270, 270, 180, 180}; e.bank = {0, 1, 0, 1, 0, 1, 0, 1};
  e.firingOrder = {1, 8, 4, 3, 6, 5, 7, 2}; e.bore = 0.1016f; e.stroke = 0.0924f; e.redlineRpm = 6500;
  e.inertia = 0.3f;
  return e;
}
inline ExhaustSpec exhaustV8() {
  ExhaustSpec x = exhaustI4();
  x.headers.assign(8, {0.75f, 0.044f});
  x.collector = Collector::PerBank; x.crossover = Crossover::HPipe; x.crossPipe = {0.25f, 0.06f};
  x.secondary = {0.4f, 0.063f}; x.midPipe = {1.4f, 0.063f}; x.outlets = 2;
  x.tailpipe = {0.6f, 0.063f}; x.mufflerVolume = 0.012f;
  return x;
}
inline EngineSpec v12() {
  EngineSpec e = i4();
  e.layout = Layout::V; e.cylinders = 12; e.bankAngleDeg = 60;
  e.crankPinDeg.clear(); e.bank.clear(); e.firingOrder.clear();
  for (int k = 0; k < 12; ++k) {
    float axis = (k % 2 == 0) ? 30.f : -30.f;
    float pin = axis - 60.f * k;
    pin = std::fmod(pin + 7200.f, 360.f);
    e.crankPinDeg.push_back(pin); e.bank.push_back(k % 2); e.firingOrder.push_back(k + 1);
  }
  e.bore = 0.089f; e.stroke = 0.0804f; e.redlineRpm = 8500; e.inertia = 0.35f;
  return e;
}
inline ExhaustSpec exhaustV12() {
  ExhaustSpec x = exhaustV8();
  x.headers.assign(12, {0.6f, 0.040f});
  x.crossover = Crossover::None; x.muffler = Muffler::StraightThrough;
  return x;
}
inline EngineSpec single() {
  EngineSpec e = i4();
  e.layout = Layout::Single; e.cylinders = 1; e.crankPinDeg = {0}; e.bank = {0}; e.firingOrder = {1};
  e.bore = 0.1f; e.stroke = 0.08f; e.inertia = 0.05f;
  return e;
}
inline ExhaustSpec exhaustSingle() {
  ExhaustSpec x = exhaustI4();
  x.headers = {{0.9f, 0.045f}}; x.collector = Collector::FourIntoOne; x.cat = false; x.resonator = false;
  x.muffler = Muffler::StraightThrough; x.midPipe = {0.3f, 0.045f};
  return x;
}
struct Pair { EngineSpec e; ExhaustSpec x; const char* name; };
inline std::vector<Pair> testConfigs() {
  return {{i4(), exhaustI4(), "i4"}, {flat4(), exhaustFlat4Unequal(), "flat4"},
          {v8cross(), exhaustV8(), "v8cross"}, {v12(), exhaustV12(), "v12"},
          {single(), exhaustSingle(), "single"}};
}
}  // namespace es::test

#include "es/CarConfig.h"
#include <memory>
namespace es::test {
inline std::shared_ptr<CarConfig> config(const EngineSpec& e, const ExhaustSpec& x) {
  auto c = std::make_shared<CarConfig>();
  c->engine = e; c->exhaust = x; c->car = hatch(); c->intake = defaultIntake(e);
  return c;
}
}  // namespace es::test
