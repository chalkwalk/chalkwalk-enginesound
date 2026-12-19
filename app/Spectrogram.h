#pragma once
#include <vector>

// Log-frequency spectrogram as a GL texture. Live mode scrolls (circular
// columns, uploaded one at a time); static mode renders a whole signal once.
class Spectrogram {
 public:
  static constexpr int kRows = 256;
  static constexpr float kFMin = 20.f, kFMax = 16000.f;
  Spectrogram(int columns, int hop, int fftSize = 4096, float fs = 48000.f);
  ~Spectrogram();
  // Live: feed samples; `rpm`/`cyl` are tagged onto each new column.
  void push(const float* x, int n, float rpm, int cylinders);
  // Static: replace contents with the spectrogram of a whole signal.
  void renderWhole(const std::vector<float>& x);
  unsigned texture() const { return tex_; }
  int columns() const { return cols_; }
  int head() const { return head_; }  // next column to be written (live)
  float rpmAt(int col) const { return rpm_[col]; }
  int cylindersAt(int col) const { return cyl_[col]; }
  float hopSeconds() const { return hop_ / fs_; }
  static float rowOf(float freq);     // 0 = top (fMax) .. kRows = bottom (fMin)
  float floorDb = -100.f, rangeDb = 80.f;

 private:
  void column(const float* frame, unsigned char* rgbaColumn);
  void ensureTexture();
  int cols_, hop_, n_;
  float fs_;
  unsigned tex_ = 0;
  int head_ = 0;
  std::vector<float> window_, hist_, re_, im_;
  int histFill_ = 0;
  std::vector<unsigned char> pixels_, colBuf_;
  std::vector<float> rpm_;
  std::vector<int> cyl_;
  std::vector<int> rowBin0_, rowBin1_;
};
