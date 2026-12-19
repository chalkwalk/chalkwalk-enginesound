#pragma once
#include <cmath>
#include <cstddef>
#include <utility>

namespace es {
// In-place iterative radix-2 complex FFT. n must be a power of two.
inline void fft(float* re, float* im, size_t n, bool inverse = false) {
  for (size_t i = 1, j = 0; i < n; ++i) {
    size_t bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { std::swap(re[i], re[j]); std::swap(im[i], im[j]); }
  }
  for (size_t len = 2; len <= n; len <<= 1) {
    const double ang = 2 * M_PI / double(len) * (inverse ? 1 : -1);
    const float wr = float(std::cos(ang)), wi = float(std::sin(ang));
    for (size_t i = 0; i < n; i += len) {
      float cr = 1, ci = 0;
      for (size_t k = 0; k < len / 2; ++k) {
        const size_t a = i + k, b = a + len / 2;
        const float tr = re[b] * cr - im[b] * ci, ti = re[b] * ci + im[b] * cr;
        re[b] = re[a] - tr; im[b] = im[a] - ti;
        re[a] += tr; im[a] += ti;
        const float nr = cr * wr - ci * wi;
        ci = cr * wi + ci * wr; cr = nr;
      }
    }
  }
  if (inverse) for (size_t i = 0; i < n; ++i) { re[i] /= float(n); im[i] /= float(n); }
}
}  // namespace es
