#pragma once
#include "es/EngineSpec.h"
#include "es/ExhaustSpec.h"
#include "es/IntakeSpec.h"
#include "es/TurboModel.h"
#include "es/Vehicle.h"
#include "es/layers/Combustion.h"
#include <string>

namespace es {

struct CarConfig {
  std::string name = "unnamed";
  EngineSpec engine;
  ExhaustSpec exhaust;
  IntakeSpec intake;
  CarSpec car;
  CombustionParams combustion;
  TurboSpec turbo;
};

}  // namespace es
