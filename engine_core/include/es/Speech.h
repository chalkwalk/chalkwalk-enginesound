#pragma once
// Spoken phrases played straight to the ears, as a helmet's intercom does (a rally co-driver's): over the car's own sound, which the
// earpieces shut out a little while someone speaks. The phrases are made beforehand (race/assets/make_codriver.py).
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

namespace es {

class SpeechPack {
 public:
  bool load(const std::string& path);  // (not on the audio thread)
  int find(const std::string& words) const;  // -1: not in it
  float seconds(int phrase) const { return float(phrases_[size_t(phrase)].n) / rate_; }
  int count() const { return int(phrases_.size()); }
  const std::string& words(int phrase) const { return phrases_[size_t(phrase)].words; }

 private:
  friend class Speech;
  struct Phrase { size_t at = 0, n = 0; std::string words; };
  float rate_ = 16000.f;
  std::vector<Phrase> phrases_;
  std::vector<int16_t> samples_;
};

// What is to be said: the game writes phrases in turn, the audio thread says them one after another. One writer, one reader
class SpeechQueue {
 public:
  static constexpr unsigned kRoom = 16;
  bool say(int phrase, float gap) {  // gap: silence before it, s. False: full
    const unsigned w = in_.load(std::memory_order_relaxed);
    if (w - out_.load(std::memory_order_acquire) >= kRoom) return false;
    item_[w % kRoom] = {phrase, gap};
    in_.store(w + 1, std::memory_order_release);
    return true;
  }
  void hush() { hush_.fetch_add(1); }  // what is being said, and what waits, is dropped

 private:
  friend class Speech;
  struct Item { int phrase = 0; float gap = 0.f; };
  Item item_[kRoom];
  std::atomic<unsigned> in_{0}, out_{0}, hush_{0};
};

class Speech {
 public:
  void set(const SpeechPack* p, SpeechQueue* q) { pack_ = p; queue_ = q; }  // before audio starts; both outlive this
  void add(float* L, float* R, int n, float fs, float level);              // audio thread
  bool speaking() const { return phrase_ >= 0; }

 private:
  const SpeechPack* pack_ = nullptr;
  SpeechQueue* queue_ = nullptr;
  int phrase_ = -1;
  double at_ = 0;          // samples into it (below 0: the gap before)
  float over_ = 0.f, fade_ = 1.f;
  unsigned hushed_ = 0;
};

}  // namespace es
