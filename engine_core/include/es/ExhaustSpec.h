#pragma once
#include <vector>

namespace es {

struct PipeSpec { float length = 0.5f, diameter = 0.05f; };
enum class Collector { FourIntoOne, FourTwoOne, PerBank };  // FourIntoOne = all into one
enum class Crossover { None, HPipe, XPipe };
enum class Muffler { StraightThrough, Chambered, TurboStyle, None };  // None: a plain pipe of its length

struct ExhaustSpec {
  std::vector<PipeSpec> headers;  // one per cylinder, valve at end A
  Collector collector = Collector::FourIntoOne;
  Crossover crossover = Crossover::None;
  PipeSpec secondary{0.35f, 0.048f}, midPipe{1.5f, 0.05f}, crossPipe{0.25f, 0.05f};
  bool cat = true;
  PipeSpec catBody{0.15f, 0.11f};
  bool resonator = false;
  Muffler muffler = Muffler::Chambered;
  float mufflerVolume = 0.015f, mufflerLength = 0.45f;  // m³, m
  int outlets = 1;                                      // 1 or 2
  PipeSpec tailpipe{0.5f, 0.05f};
};

}  // namespace es
