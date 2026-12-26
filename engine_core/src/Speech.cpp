#include "es/Speech.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>

namespace es {

bool SpeechPack::load(const std::string& path) {
  phrases_.clear();
  samples_.clear();
  std::ifstream f(path, std::ios::binary);
  std::string line;
  size_t count = 0;
  if (!std::getline(f, line) || line != "ESVOICE1" || !(f >> rate_ >> count) || !(rate_ >= 8000.f) || count > 10000) return false;
  std::vector<Phrase> read;
  size_t end = 0;
  for (size_t i = 0; i < count; ++i) {
    Phrase p;
    if (!(f >> p.at >> p.n)) return false;
    f.get();  // (the space)
    if (!std::getline(f, p.words)) return false;
    end = std::max(end, p.at + p.n);
    read.push_back(std::move(p));
  }
  const std::vector<char> raw((std::istreambuf_iterator<char>(f)), {});
  if (raw.size() != end) return false;
  samples_.reserve(raw.size());
  for (char c : raw) {
    const float y = float(uint8_t(c)) / 127.5f - 1.f;
    const float x = std::copysign((std::pow(256.f, std::fabs(y)) - 1.f) / 255.f, y);  // (mu-law)
    samples_.push_back(int16_t(std::lround(32767.f * x)));
  }
  phrases_ = std::move(read);
  return true;
}

int SpeechPack::find(const std::string& words) const {
  for (size_t i = 0; i < phrases_.size(); ++i) if (phrases_[i].words == words) return int(i);
  return -1;
}

void Speech::add(float* L, float* R, int n, float fs, float level) {
  if (!pack_ || !queue_) return;
  if (const unsigned h = queue_->hush_.load(); h != hushed_) {
    hushed_ = h;
    queue_->out_.store(queue_->in_.load(std::memory_order_acquire), std::memory_order_release);
    if (phrase_ >= 0) fade_ = 0.999f;  // (5 ms, no click)
  }
  const unsigned out = queue_->out_.load(std::memory_order_relaxed);
  const bool waiting = out != queue_->in_.load(std::memory_order_acquire);
  if (phrase_ < 0 && !waiting && over_ < 1e-3f) { over_ = 0.f; return; }
  const double step = pack_->rate_ / fs;
  const float near_ = 1.f - std::exp(-1.f / (0.04f * fs)), away = 1.f / (0.005f * fs);
  for (int i = 0; i < n; ++i) {
    if (phrase_ < 0) {
      const unsigned o = queue_->out_.load(std::memory_order_relaxed);
      if (o != queue_->in_.load(std::memory_order_acquire)) {
        const SpeechQueue::Item it = queue_->item_[o % SpeechQueue::kRoom];
        queue_->out_.store(o + 1, std::memory_order_release);
        if (it.phrase >= 0 && it.phrase < pack_->count()) { phrase_ = it.phrase; at_ = -double(it.gap * pack_->rate_); fade_ = 1.f; }
      }
    }
    float x = 0.f;
    if (phrase_ >= 0) {
      const SpeechPack::Phrase& p = pack_->phrases_[size_t(phrase_)];
      if (at_ >= 0.) {
        // between its samples by a cubic (Catmull-Rom)
        const long k = long(at_);
        const float t = float(at_ - double(k));
        auto s = [&](long j) { return j >= 0 && j < long(p.n) ? float(pack_->samples_[p.at + size_t(j)]) / 32768.f : 0.f; };
        const float a = s(k - 1), b = s(k), c = s(k + 1), d = s(k + 2);
        x = b + 0.5f * t * (c - a + t * (2.f * a - 5.f * b + 4.f * c - d + t * (3.f * (b - c) + d - a)));
      }
      at_ += step;
      if (fade_ < 1.f) fade_ -= away;
      if (at_ >= double(p.n) || fade_ <= 0.f) phrase_ = -1;
    }
    over_ += ((phrase_ >= 0 ? 1.f : 0.f) - over_) * near_;
    const float under = 1.f - 0.3f * over_, v = level * std::max(fade_, 0.f) * x;  // (the earpieces: 3 dB off the car, a prior)
    L[i] = std::clamp(L[i] * under + v, -1.f, 1.f);
    R[i] = std::clamp(R[i] * under + v, -1.f, 1.f);
  }
}

}  // namespace es
