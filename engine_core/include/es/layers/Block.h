#pragma once
#include "es/Layer.h"
#include <cstdint>
#include <vector>

namespace es {

class Combustion;

struct BlockParams {
  float gain = 1.f;   // overall scale on the radiated level
  uint32_t seed = 7;  // mode shapes and frequency jitter
};

// Engine block (DESIGN §6.4): combustion noise through the structure.
// The gas force on each piston, (P − p_atm)·A, drives a bank of structural
// modes (block, head, skirt and covers) spread from ~450 to ~3500 Hz for a
// 2 L engine, scaled by size (cube root of displacement): bigger engines ring
// lower. Each cylinder couples to each mode by its position along the bank.
// Modal velocities radiate (efficiency rising toward ~1 kHz) from one point
// in the engine bay as ρ/(4π)·dQ/dt, like the tailpipe.
// Reads cylinder pressure from the Combustion layer, which must run first.
class Block : public Layer {
 public:
  Block(const EngineSpec&, float fs, const Combustion* src, BlockParams = {});
  const char* name() const override { return "block"; }
  void pre(const EngineState&, Network&) override;
  int pointCount() const override { return 1; }
  float pointOut(int) const override { return out_; }
  RadiatorTap pointTap(int) const override { return {1.2f, 0.f, 0.5f, true}; }
  int modeCount() const { return int(modes_.size()); }
  float modeHz(int k) const { return modes_[k].hz; }

 private:
  struct Mode {
    float hz, b0, a1, a2, scale;   // band-pass biquad (b1 = 0, b2 = −b0), velocity per newton
    float rad;                     // radiating volume velocity per unit velocity (m²), signed
    std::vector<float> phi;        // coupling per cylinder
    float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  };
  const Combustion* src_;
  int cyl_;
  float fs_, pistonArea_, gain_;
  std::vector<Mode> modes_;
  float q_ = 0, out_ = 0;  // volume velocity, radiated pressure at 1 m
  bool started_ = false;
  float hb0_ = 1, hb1_ = 0, hb2_ = 0, ha1_ = 0, ha2_ = 0, hx1_ = 0, hx2_ = 0, hy1_ = 0, hy2_ = 0;
};

}  // namespace es
