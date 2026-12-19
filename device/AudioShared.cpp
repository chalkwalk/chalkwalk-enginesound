#include "AudioShared.h"
#include <algorithm>
#include <chrono>

void AudioShared::render(float* out, int frames) {
  auto t0 = std::chrono::steady_clock::now();
  for (int off = 0; off < frames; off += 4096) {
    const int n = std::min(4096, frames - off);
    synth.process(L, R, n);
    for (int i = 0; i < n; ++i) mono[i] = 0.5f * (L[i] + R[i]);
    scope.push(mono, size_t(n));
    const std::vector<float>* r = refPlay.load() ? ref.load() : nullptr;
    size_t pos = refPos.load();
    for (int i = 0; i < n; ++i) {
      float l = L[i], rr = R[i];
      if (r) {
        const float v = pos < r->size() ? (*r)[pos++] : 0.f;
        l = rr = v;
      }
      out[2 * (off + i)] = l;
      out[2 * (off + i) + 1] = rr;
    }
    if (r) {
      refPos.store(pos);
      if (pos >= r->size()) refPlay.store(false);
    }
    if (recording.load()) rec.push(out + 2 * off, size_t(2 * n));
  }
  const double used = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const double budget = frames / 48000.0;
  dspLoad.store(float(used / budget));
  if (used > budget) lateCallbacks.fetch_add(1);
}
