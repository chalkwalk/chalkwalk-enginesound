#pragma once
#include <atomic>
#include <cstddef>
#include <vector>

// Lock-free single-producer / single-consumer ring of floats.
class Ring {
 public:
  explicit Ring(size_t capacityPow2) : buf_(capacityPow2), mask_(capacityPow2 - 1) {}
  // Producer: writes what fits, drops the rest (the reader fell behind).
  size_t push(const float* x, size_t n) {
    const size_t w = w_.load(std::memory_order_relaxed), r = r_.load(std::memory_order_acquire);
    const size_t space = buf_.size() - (w - r);
    if (n > space) n = space;
    for (size_t i = 0; i < n; ++i) buf_[(w + i) & mask_] = x[i];
    w_.store(w + n, std::memory_order_release);
    return n;
  }
  size_t pop(float* x, size_t n) {
    const size_t r = r_.load(std::memory_order_relaxed), w = w_.load(std::memory_order_acquire);
    if (n > w - r) n = w - r;
    for (size_t i = 0; i < n; ++i) x[i] = buf_[(r + i) & mask_];
    r_.store(r + n, std::memory_order_release);
    return n;
  }
  size_t available() const { return w_.load(std::memory_order_acquire) - r_.load(std::memory_order_relaxed); }

 private:
  std::vector<float> buf_;
  size_t mask_;
  std::atomic<size_t> w_{0}, r_{0};
};
