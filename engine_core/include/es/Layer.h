#pragma once
#include "es/Network.h"
#include "es/Vehicle.h"

namespace es {

enum class Tier { Accurate, Cheap };

// A sound source. Each base-rate sample the Synth calls pre() for every layer,
// ticks the network, then post(). Layers always run, so one can read another's
// state (the block reads cylinder pressure). Muting: a layer that drives a
// network scales its own sources there by gate() (impedances unchanged), so a
// network can carry one layer's sound without another's; a layer's outputs
// (point sources; the exhaust's open ends for combustion) stay open while it,
// or any layer that feeds() it, is audible.
class Layer {
 public:
  virtual ~Layer() = default;
  virtual const char* name() const = 0;
  virtual void pre(const EngineState&, Network&) = 0;
  virtual void post(const EngineState&, Network&) {}
  // Point sources the listener mixes beside the network's open ends (a layer
  // that radiates from the engine, not through the exhaust). Pressure at 1 m.
  virtual int pointCount() const { return 0; }
  virtual float pointOut(int) const { return 0.f; }
  virtual RadiatorTap pointTap(int) const { return {}; }
  // True if this layer injects into layer `i`'s network (so i's output must stay open).
  virtual bool feeds(int) const { return false; }
  float gate() const { return muted ? 0.f : level; }
  bool muted = false, solo = false;
  Tier tier = Tier::Accurate;
  float level = 1.f;
  double lastBlockMicros = 0;  // filled by the Synth's timer
};

}  // namespace es
