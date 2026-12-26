#pragma once
// Takes a DirectTable (es/Direct.h) from the full model: runs it at each speed and load of a grid, folds the sound
// by the crank's angle into one mean cycle, and measures what is left as noise. Not real-time: about 10 s a car.
#include "es/CarConfig.h"
#include "es/Direct.h"

namespace es::render {
struct DirectFitOptions { int speeds = 26; int cycles = 16; int soloLayer = -1; };
DirectTable fitDirect(const CarConfig&, const DirectFitOptions& = {});
// the same sound straight from the full model, at 1 m: `seconds` at a steady speed and load (0: closed throttle), once
// it has settled. For comparing the two. crankEnd: the crank's angle at the last sample, degrees
std::vector<float> steadyFull(const CarConfig&, float rpm, float load, float seconds, double* crankEnd = nullptr, int soloLayer = -1, bool cut = false);  // cut: DirectTable::held
}  // namespace es::render
