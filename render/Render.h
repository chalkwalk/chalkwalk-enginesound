#pragma once
#include "es/CarConfig.h"
#include <string>
#include <vector>

namespace es::render {

struct DriveEvent { float t = 0, throttle = 0, brake = 0, clutch = 1; int gear = 0; bool starter = false; };
struct Drive {
  std::vector<DriveEvent> events;
  float duration = 5;
  bool autoShift = false;
  float autoShiftRpm = 0, shiftTime = 0.25f;  // rpm 0 = 92% of redline
  int maxGear = 99;
};
struct ForcedCurve { std::vector<float> t, rpm, load; };  // load optional (empty = 1)

bool parseDrive(const std::string& json, Drive&, std::string* err);
bool parseForcedCurve(const std::string& csv, ForcedCurve&, std::string* err);

struct Options {
  int soloLayer = -1;
  float masterGain = 0.3f;
  int oversample = 2;
  bool wantCsv = false;
  int listener = 0;  // ListenerPos: 0 behind the car, 1 engine bay
};
struct Result {
  std::vector<float> stereo;  // interleaved
  std::string csv;            // engine state every 10 ms
  double audioSeconds = 0, wallSeconds = 0;
  std::vector<double> layerMicros;  // mean per 256-sample block
  double networkMicros = 0, blockMicros = 0;
};

// Runs a drive (or a forced rpm/load curve) through the Synth.
Result run(const CarConfig&, const Drive&, const ForcedCurve* forced, const Options&);

}  // namespace es::render
