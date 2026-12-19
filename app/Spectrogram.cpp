#include "Spectrogram.h"
#include "Gl.h"
#include "es/Fft.h"
#include <algorithm>
#include <cmath>

namespace {
// dark → violet → orange → pale yellow
void colour(float t, unsigned char* p) {
  t = std::min(1.f, std::max(0.f, t));
  const float stops[5][3] = {{0.02f, 0.02f, 0.05f}, {0.25f, 0.05f, 0.40f}, {0.75f, 0.15f, 0.35f},
                             {0.98f, 0.55f, 0.10f}, {1.0f, 0.95f, 0.70f}};
  const float x = t * 4.f;
  const int i = std::min(3, int(x));
  const float f = x - i;
  for (int c = 0; c < 3; ++c) p[c] = (unsigned char)(255.f * (stops[i][c] + f * (stops[i + 1][c] - stops[i][c])));
  p[3] = 255;
}
}  // namespace

float Spectrogram::rowOf(float f) {
  const float a = std::log(kFMax / std::max(f, 1.f)) / std::log(kFMax / kFMin);
  return a * kRows;
}

Spectrogram::Spectrogram(int columns, int hop, int fftSize, float fs)
    : cols_(columns), hop_(hop), n_(fftSize), fs_(fs) {
  window_.resize(n_);
  for (int i = 0; i < n_; ++i) window_[i] = 0.5f - 0.5f * std::cos(2.f * float(M_PI) * i / (n_ - 1));
  hist_.assign(n_, 0.f);
  re_.resize(n_); im_.resize(n_);
  pixels_.assign(size_t(cols_) * kRows * 4, 0);
  for (size_t i = 3; i < pixels_.size(); i += 4) pixels_[i] = 255;
  colBuf_.resize(kRows * 4);
  rpm_.assign(cols_, 0.f);
  cyl_.assign(cols_, 0);
  // each row covers a band of FFT bins between its edges
  for (int r = 0; r < kRows; ++r) {
    const float fTop = kFMax * std::pow(kFMin / kFMax, float(r) / kRows);
    const float fBot = kFMax * std::pow(kFMin / kFMax, float(r + 1) / kRows);
    int b0 = int(fBot / fs_ * n_), b1 = int(fTop / fs_ * n_);
    b0 = std::max(1, b0); b1 = std::max(b0, b1);
    rowBin0_.push_back(b0); rowBin1_.push_back(b1);
  }
}

Spectrogram::~Spectrogram() { if (tex_) gl::api().DeleteTextures(1, &tex_); }

void Spectrogram::ensureTexture() {
  if (tex_) return;
  auto& g = gl::api();
  g.GenTextures(1, &tex_);
  g.BindTexture(gl::TEXTURE_2D, tex_);
  g.TexParameteri(gl::TEXTURE_2D, gl::TEXTURE_MIN_FILTER, gl::LINEAR);
  g.TexParameteri(gl::TEXTURE_2D, gl::TEXTURE_MAG_FILTER, gl::LINEAR);
  g.TexParameteri(gl::TEXTURE_2D, gl::TEXTURE_WRAP_S, gl::REPEAT);
  g.TexParameteri(gl::TEXTURE_2D, gl::TEXTURE_WRAP_T, gl::CLAMP_TO_EDGE);
  g.PixelStorei(gl::UNPACK_ALIGNMENT, 1);
  g.TexImage2D(gl::TEXTURE_2D, 0, gl::RGBA8, cols_, kRows, 0, gl::RGBA, gl::UNSIGNED_BYTE, pixels_.data());
}

void Spectrogram::column(const float* frame, unsigned char* out) {
  for (int i = 0; i < n_; ++i) { re_[i] = frame[i] * window_[i]; im_[i] = 0.f; }
  es::fft(re_.data(), im_.data(), size_t(n_));
  const float norm = 4.f / (n_ * n_);
  for (int r = 0; r < kRows; ++r) {
    float m = 0;
    for (int b = rowBin0_[r]; b <= rowBin1_[r]; ++b) m = std::max(m, re_[b] * re_[b] + im_[b] * im_[b]);
    const float db = 10.f * std::log10(m * norm + 1e-20f);
    colour((db - floorDb) / rangeDb, out + 4 * r);
  }
}

void Spectrogram::push(const float* x, int n, float rpm, int cylinders) {
  ensureTexture();
  auto& g = gl::api();
  for (int i = 0; i < n; ++i) {
    hist_[histFill_++] = x[i];
    if (histFill_ < n_) continue;
    column(hist_.data(), colBuf_.data());
    for (int r = 0; r < kRows; ++r)
      std::copy(colBuf_.begin() + 4 * r, colBuf_.begin() + 4 * r + 4, pixels_.begin() + (size_t(r) * cols_ + head_) * 4);
    g.BindTexture(gl::TEXTURE_2D, tex_);
    g.PixelStorei(gl::UNPACK_ALIGNMENT, 1);
    g.TexSubImage2D(gl::TEXTURE_2D, 0, head_, 0, 1, kRows, gl::RGBA, gl::UNSIGNED_BYTE, colBuf_.data());
    rpm_[head_] = rpm;
    cyl_[head_] = cylinders;
    head_ = (head_ + 1) % cols_;
    std::copy(hist_.begin() + hop_, hist_.end(), hist_.begin());
    histFill_ = n_ - hop_;
  }
}

void Spectrogram::renderWhole(const std::vector<float>& x) {
  ensureTexture();
  std::fill(pixels_.begin(), pixels_.end(), 0);
  const int cols = cols_;
  std::vector<float> frame(n_, 0.f);
  for (int c = 0; c < cols; ++c) {
    const long centre = long(double(c) / cols * double(x.size()));
    for (int i = 0; i < n_; ++i) {
      const long k = centre - n_ / 2 + i;
      frame[i] = (k >= 0 && k < long(x.size())) ? x[k] : 0.f;
    }
    column(frame.data(), colBuf_.data());
    for (int r = 0; r < kRows; ++r)
      std::copy(colBuf_.begin() + 4 * r, colBuf_.begin() + 4 * r + 4, pixels_.begin() + (size_t(r) * cols_ + c) * 4);
  }
  auto& g = gl::api();
  g.BindTexture(gl::TEXTURE_2D, tex_);
  g.PixelStorei(gl::UNPACK_ALIGNMENT, 1);
  g.TexSubImage2D(gl::TEXTURE_2D, 0, 0, 0, cols_, kRows, gl::RGBA, gl::UNSIGNED_BYTE, pixels_.data());
  head_ = 0;
}
