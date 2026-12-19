#pragma once
#include "es/EngineSpec.h"
#include "es/ExhaustSpec.h"

namespace es {

// Intake tract (DESIGN §6.2): one runner per cylinder (intake valve at end A)
// into a plenum, the throttle body, a duct, the airbox (filter inside) and the
// snorkel, whose mouth radiates inside the engine bay.
struct IntakeSpec {
  PipeSpec runner{0.30f, 0.036f};
  float plenumVolume = 0.002f;       // m³
  float throttleDiameter = 0.060f;   // m
  PipeSpec duct{0.40f, 0.070f};
  float airboxVolume = 0.008f;       // m³
  PipeSpec snorkel{0.25f, 0.060f};
};

// Sizes typical of a production engine of this displacement and bore: used
// when a preset has no intake section.
IntakeSpec defaultIntake(const EngineSpec&);

}  // namespace es
