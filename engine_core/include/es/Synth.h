#pragma once
#include "es/CarConfig.h"
#include "es/Handoff.h"
#include "es/Layer.h"
#include "es/Listener.h"
#include "es/Network.h"
#include "es/Speech.h"
#include <atomic>
#include <memory>
#include <mutex>
#include <vector>

namespace es {

constexpr int kMaxLayers = 14;

struct Meters {
  EngineState state;
  float peakL = 0, peakR = 0;
  double layerMicros[kMaxLayers] = {};
  double networkMicros = 0, blockMicros = 0;
  int layerCount = 0, clampedPipes = 0;
  float headerK = 0;
};

struct LayerControl { bool muted = false, solo = false; float level = 1.f; };

// Top level. Controls, layer switches and meters cross threads lock-free.
// A new config is built off the audio thread (pollConfig) and swapped in with
// a 50 ms crossfade; the old instance is freed off the audio thread too.
class OtherCars;

class Synth {
 public:
  explicit Synth(float fs, int oversample = 2);
  ~Synth();
  void requestConfig(std::shared_ptr<const CarConfig>);  // any non-RT thread
  void pollConfig();                                     // non-RT: build pending, free retired
  void setControls(const Controls& c) { controls_.write(c); }
  void setListener(ListenerPos p) { listener_.store(int(p)); }
  // the driver's head, for ListenerPos::Cabin (Listener::setEar)
  void setEar(float x, float y, float z) { ear_[0].store(x); ear_[1].store(y); ear_[2].store(z); }
  // whether glass and body shut the driver in (Listener::setClosed)
  void setClosed(bool c) { closed_.store(c); }
  // its windows broken out (Listener::setOpen)
  void setOpen(unsigned panes) { open_.store(panes); }
  // how stiffly the engine and the suspension are held to the body, 1 a road car's (Structure::setCar)
  void setMounts(float engine, float suspension) { mounts_.store(engine); bushes_.store(suspension); }
  void setLayer(int i, const LayerControl& c);
  // the rest of a race, heard with this car (es/Direct.h); set before audio starts, and outlives this
  void setOthers(OtherCars* o) { others_ = o; }
  // a voice over the car's sound; set before audio starts, and both outlive this
  void setSpeech(const SpeechPack* p, SpeechQueue* q) { speech_.set(p, q); }
  // how long the exhaust's heat takes to follow the load, s (3 in a car; a measuring bench doesn't wait)
  void setHeatLag(float s) { heatLag_.store(s); }
  void setMasterGain(float g) { masterGain_.store(g); }
  // the ear's getting used to quiet: below 62 dB (above 200 Hz) the sound is slowly turned up, by at most 20 dB, and at once
  // down again. A car with its engine stopped would else be silent beside the same car at full throttle (all priors)
  void setEarAdapts(bool on) { adapts_.store(on); }
  void process(float* L, float* R, int n);               // RT thread
  bool readMeters(Meters& m) { return meters_.read(m); }
  static int layerCount() { return kMaxLayers; }  // (names: layerName)
  static const char* layerName(int i);
  bool ready() const { return current_ != nullptr || incoming_.load() != nullptr; }

 private:
  struct Instance;
  void runInstance(Instance&, float* L, float* R, int n, const Controls&, Meters&);
  float fs_;
  int os_;
  TripleBuffer<Controls> controls_;
  TripleBuffer<Meters> meters_;
  TripleBuffer<EngineState> swapState_;  // read only by pollConfig
  EngineState lastState_;
  std::atomic<int> listener_{0};
  std::atomic<float> ear_[3] = {-0.40f, 0.36f, 1.10f};
  std::atomic<float> masterGain_{0.3f};
  static constexpr float kLimit = 1.2f;  // before the soft clip, which turns it into 0.83
  float limit_ = 1.f, limitBack_ = 0.f;
  std::atomic<float> heatLag_{3.f};
  std::atomic<bool> adapts_{false};
  float quietLp_ = 0.f, quietMs_ = 1.f, lift_ = 1.f;
  void hurt(float* L, float* R, int n);  // Controls::hearing
  float dull_ = 0.f, ring_ = 0.f, muffle_[4] = {0, 0, 0, 0}, ringAt_[2] = {0, 0};
  std::atomic<bool> closed_{false};
  std::atomic<unsigned> open_{0};
  std::atomic<float> mounts_{1.f}, bushes_{1.f};
  struct LayerSwitch { std::atomic<bool> muted{false}, solo{false}; std::atomic<float> level{1.f}; };  // (one block may hear a new one with an old)
  LayerSwitch layerCtl_[kMaxLayers];
  std::mutex pendingMu_;  // guards pending_ (non-RT side only)
  std::shared_ptr<const CarConfig> pending_;
  std::atomic<Instance*> incoming_{nullptr}, retired_{nullptr};
  Instance* current_ = nullptr;  // RT thread only
  Instance* fading_ = nullptr;   // RT thread only
  int fadePos_ = 0, fadeLen_;
  Controls ctl_;
  std::vector<float> scratchL_, scratchR_;
  Speech speech_;
  OtherCars* others_ = nullptr;
  std::vector<float> othersL_, othersR_;
};

}  // namespace es
