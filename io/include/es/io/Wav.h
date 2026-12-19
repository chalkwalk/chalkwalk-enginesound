#pragma once
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace es::wav {

struct Audio { std::vector<float> samples; float sampleRate = 48000; };  // mono

// Reads 16/24/32-bit PCM or 32-bit float WAV (incl. WAVE_FORMAT_EXTENSIBLE),
// mixes to mono and resamples to `targetRate`. nullopt + message otherwise.
std::optional<Audio> read(const std::string& path, std::string* error, float targetRate = 48000);
std::optional<Audio> readMemory(const uint8_t* data, size_t size, std::string* error, float targetRate = 48000);

// Writes interleaved float samples as 32-bit float WAV.
bool writeFloat(const std::string& path, const float* interleaved, size_t frames, int channels, int rate);
// Writes interleaved samples as 16/24-bit PCM (for tests and exports).
bool writePcm(const std::string& path, const float* interleaved, size_t frames, int channels, int rate, int bits);

}  // namespace es::wav
