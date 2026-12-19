#pragma once
#include "es/CarConfig.h"
#include <optional>
#include <string>
#include <string_view>

namespace es {
// Parses a car preset from JSON text (no file access; hosts read files).
// Rejects missing required fields, mismatched per-cylinder arrays, and
// firing orders the crank geometry cannot realise.
std::optional<CarConfig> parseConfig(std::string_view json, std::string* error);
std::string serializeConfig(const CarConfig&);
}  // namespace es
