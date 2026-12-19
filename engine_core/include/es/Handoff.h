#pragma once
#include <atomic>

namespace es {

// Lock-free single-writer / single-reader latest-value handoff.
template <class T>
class TripleBuffer {
 public:
  void write(const T& v) {
    buf_[back_] = v;
    int prev = mid_.exchange(back_ | kDirty, std::memory_order_acq_rel);
    back_ = prev & kIndex;
  }
  // Returns true and fills `out` if a new value arrived since the last read.
  bool read(T& out) {
    if (!(mid_.load(std::memory_order_acquire) & kDirty)) return false;
    int prev = mid_.exchange(front_, std::memory_order_acq_rel);
    front_ = prev & kIndex;
    out = buf_[front_];
    return true;
  }

 private:
  static constexpr int kDirty = 4, kIndex = 3;
  T buf_[3]{};
  std::atomic<int> mid_{1};
  int back_ = 0, front_ = 2;
};

}  // namespace es
