#include "es/io/Wav.h"
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>

namespace es::wav {
namespace {
uint32_t u32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | (uint32_t(p[3]) << 24); }
uint16_t u16(const uint8_t* p) { return uint16_t(p[0] | (p[1] << 8)); }

// Windowed-sinc resampler (16 taps per side, Blackman), offline.
std::vector<float> resample(const std::vector<float>& x, float from, float to) {
  if (std::fabs(from - to) < 0.5f || x.empty()) return x;
  const double ratio = double(to) / from;
  const size_t n = size_t(std::floor(x.size() * ratio));
  const double cutoff = std::min(1.0, ratio) * 0.95;
  const int taps = 16;
  std::vector<float> y(n);
  for (size_t i = 0; i < n; ++i) {
    const double t = i / ratio;
    const long c = long(std::floor(t));
    double acc = 0, wsum = 0;
    for (long k = c - taps + 1; k <= c + taps; ++k) {
      if (k < 0 || k >= long(x.size())) continue;
      const double d = t - k;
      const double s = d == 0 ? 1.0 : std::sin(M_PI * d * cutoff) / (M_PI * d * cutoff);
      const double w = 0.42 + 0.5 * std::cos(M_PI * d / taps) + 0.08 * std::cos(2 * M_PI * d / taps);
      acc += x[k] * s * w;
      wsum += s * w;
    }
    y[i] = float(wsum != 0 ? acc / wsum : 0);
  }
  return y;
}
}  // namespace

std::optional<Audio> readMemory(const uint8_t* d, size_t size, std::string* err, float target) {
  auto fail = [&](const char* m) -> std::optional<Audio> { if (err) *err = m; return std::nullopt; };
  if (size < 12 || std::memcmp(d, "RIFF", 4) != 0 || std::memcmp(d + 8, "WAVE", 4) != 0)
    return fail("not a WAV file");
  int fmt = 0, ch = 0, bits = 0;
  uint32_t rate = 0;
  const uint8_t* data = nullptr;
  size_t dataLen = 0;
  for (size_t p = 12; p + 8 <= size;) {
    const uint32_t len = u32(d + p + 4);
    const uint8_t* body = d + p + 8;
    const size_t avail = std::min<size_t>(len, size - (p + 8));
    if (!std::memcmp(d + p, "fmt ", 4) && avail >= 16) {
      fmt = u16(body); ch = u16(body + 2); rate = u32(body + 4); bits = u16(body + 14);
      if (fmt == 0xFFFE && avail >= 26) fmt = u16(body + 24);
    } else if (!std::memcmp(d + p, "data", 4)) {
      data = body; dataLen = avail;
    }
    p += 8 + len + (len & 1);
  }
  if (!fmt || !ch || !rate) return fail("WAV has no usable format chunk");
  if (!data || dataLen == 0) return fail("WAV has no audio data");
  const bool isFloat = fmt == 3 && bits == 32;
  const bool isPcm = fmt == 1 && (bits == 16 || bits == 24 || bits == 32);
  if (!isFloat && !isPcm) return fail("unsupported WAV encoding (need 16/24/32-bit PCM or 32-bit float)");
  const int bps = bits / 8;
  const size_t frames = dataLen / (size_t(bps) * ch);
  if (frames == 0) return fail("WAV has no audio data");
  std::vector<float> mono(frames);
  for (size_t f = 0; f < frames; ++f) {
    float acc = 0;
    for (int c = 0; c < ch; ++c) {
      const uint8_t* s = data + (f * ch + c) * bps;
      float v;
      if (isFloat) { std::memcpy(&v, s, 4); }
      else if (bits == 16) v = int16_t(u16(s)) / 32768.f;
      else if (bits == 24) { int32_t i = (s[0] << 8) | (s[1] << 16) | (s[2] << 24); v = (i >> 8) / 8388608.f; }
      else v = int32_t(u32(s)) / 2147483648.f;
      acc += v;
    }
    mono[f] = acc / ch;
  }
  Audio a;
  a.samples = resample(mono, float(rate), target);
  a.sampleRate = target;
  return a;
}

std::optional<Audio> read(const std::string& path, std::string* err, float target) {
  std::ifstream f(path, std::ios::binary);
  if (!f) { if (err) *err = "cannot open file"; return std::nullopt; }
  std::vector<uint8_t> buf((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  return readMemory(buf.data(), buf.size(), err, target);
}

static bool writeRaw(const std::string& path, int fmt, int bits, const std::vector<uint8_t>& pcm, int ch, int rate) {
  std::ofstream f(path, std::ios::binary);
  if (!f) return false;
  auto w32 = [&](uint32_t v) { uint8_t b[4] = {uint8_t(v), uint8_t(v >> 8), uint8_t(v >> 16), uint8_t(v >> 24)}; f.write((char*)b, 4); };
  auto w16 = [&](uint16_t v) { uint8_t b[2] = {uint8_t(v), uint8_t(v >> 8)}; f.write((char*)b, 2); };
  f.write("RIFF", 4); w32(36 + uint32_t(pcm.size())); f.write("WAVE", 4);
  f.write("fmt ", 4); w32(16); w16(uint16_t(fmt)); w16(uint16_t(ch)); w32(rate);
  w32(rate * ch * bits / 8); w16(uint16_t(ch * bits / 8)); w16(uint16_t(bits));
  f.write("data", 4); w32(uint32_t(pcm.size()));
  f.write((const char*)pcm.data(), pcm.size());
  return bool(f);
}

bool writeFloat(const std::string& path, const float* x, size_t frames, int ch, int rate) {
  std::vector<uint8_t> pcm(frames * ch * 4);
  std::memcpy(pcm.data(), x, pcm.size());
  return writeRaw(path, 3, 32, pcm, ch, rate);
}

bool writePcm(const std::string& path, const float* x, size_t frames, int ch, int rate, int bits) {
  const int bps = bits / 8;
  std::vector<uint8_t> pcm(frames * ch * bps);
  for (size_t i = 0; i < frames * ch; ++i) {
    const float v = std::max(-1.f, std::min(1.f, x[i]));
    const int32_t q = int32_t(std::lround(v * (bits == 16 ? 32767.0 : 8388607.0)));
    for (int b = 0; b < bps; ++b) pcm[i * bps + b] = uint8_t(q >> (8 * b));
  }
  return writeRaw(path, 1, bits, pcm, ch, rate);
}

}  // namespace es::wav
