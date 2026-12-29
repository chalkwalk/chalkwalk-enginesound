#pragma once
// The cheap sound of a whole engine (G6; DESIGN §6.10): no pipes, no waves. At a steady speed and load the full
// model repeats itself every engine cycle, but for its noise. So a table holds, over a grid of speeds and loads,
// each half-order's strength and phase, the noise that is left in bands, and how that noise swells through the
// cycle; all taken from the full model (render/DirectFit.h), so from the engine's specification. The voice
// builds one cycle of sound from it a hundred times a second and plays it at the crank's speed.
#include "es/AirPath.h"
#include "es/Clatter.h"
#include "es/Echoes.h"
#include "es/Handoff.h"
#include "es/TurboModel.h"
#include "es/Vehicle.h"
#include "es/layers/Crash.h"
#include "es/layers/Tyres.h"
#include <array>
#include <atomic>
#include <cmath>
#include <complex>
#include <memory>
#include <string>
#include <vector>

namespace es {

constexpr int kDirectBands = 28;  // thirds of an octave from 31.5 Hz to 16 kHz
constexpr int kDirectGate = 32;   // parts of a cycle
inline float directBandHz(int b) { return 1000.f * std::pow(2.f, float(b - 15) / 3.f); }

struct DirectNode {
  std::vector<std::complex<float>> order;   // half-orders 1, 2, ...: pressure at 1 m, Pa (peak)
  std::array<float, kDirectBands> noise{};  // Pa rms in each band
  std::array<float, kDirectGate> gate{};    // the noise's strength through the cycle, mean square 1
  float wander = 0, wanderKeep = 0;         // how far the crank runs ahead and behind, rms, cycles; and the share left a cycle later
};

// tells one preset file's text from another, so that a table made from an older one shows (FNV-1a)
inline uint32_t directSource(const std::string& text) {
  uint32_t h = 2166136261u;
  for (unsigned char c : text) h = (h ^ c) * 16777619u;
  return h;
}

struct DirectTable {
  uint32_t source = 0;
  std::vector<float> rpm, load;   // load[0] = 0: the closed throttle, fuel cut
  std::vector<DirectNode> node;   // [load * rpm.size() + rpm]
  std::vector<DirectNode> held;   // [rpm], or none: foot down, fuel or spark cut, as such an engine's box shifts
  const DirectNode& at(size_t l, size_t r) const { return node[l * rpm.size() + r]; }
  bool save(const std::string& path) const;
  static std::shared_ptr<const DirectTable> read(const std::string& path);  // null if missing or broken
};

// One engine. Not thread-safe; process() neither allocates nor locks.
class DirectVoice {
 public:
  explicit DirectVoice(float fs, uint32_t seed = 1);
  void setTable(const DirectTable* t) { table_ = t; }  // (kept alive by the caller)
  // fuelCut: as with the foot off; held: with it down (a shift, a limiter), where the table has it
  void set(float rpm, float load, bool fuelCut, bool running, bool held = false) { rpm_ = pace_ * rpm; load_ = load; cut_ = fuelCut; run_ = running; held_ = held; }
  // the tyres' roar at this road speed and surface (layers/Rolling.h has the levels and their source); 0: none
  void setRoad(float speedMs, int surface, float wet = 0.f) { speed_ = speedMs; surface_ = surface; wet_ = wet; }
  // The i-th of several of one model (0, 1, ...): its crank stands elsewhere at first, and turns 0.4 to 1.6 % faster or slower than it is
  // told, no two alike. A tyre worn from 8 mm to 2 is 2 % smaller and turns its engine so much faster; idles differ more. Told the same
  // revs to 0.2 %, as cars in a pack were for most of a race, their notes beat once a second or slower: one engine through a phaser
  void setOne(int i) {
    static constexpr float kOff[8] = {1, -3, 4, -1, 2, -4, 3, -2};
    pace_ = 1.f + 0.004f * kOff[i & 7];
    phase_ = double((i * 5 + 3) & 7) / 8. + 0.03;
  }
  void process(float* out, int n);  // pressure at 1 m, written
 private:
  static constexpr int kCycle = 2048, kHop = 512;
  void build();
  const DirectTable* table_ = nullptr;
  float fs_, speed_ = 0, rpm_ = 0, load_ = 0, cutMix_ = 0, heldMix_ = 0, level_ = 0;
  int surface_ = 0;
  float wet_ = 0;
  bool cut_ = false, run_ = false, held_ = false;
  float pace_ = 1.f;
  double phase_ = 0;  // of a cycle
  int left_ = 0;
  uint32_t rng_;
  std::vector<float> cycle_[2], noise_[2], road_[2], window_, re_, im_;
  std::array<float, kDirectGate> gate_[2] = {};
  int now_ = 0;
  float inc_ = 0, incTo_ = 0, wander_ = 0, slip_[2] = {};
  float gauss();
};

// Another car as the listener hears it, from the game each frame. x, y, z: from the listener, m, ahead, left, up.
struct OtherCar {
  float x = 0, y = 0, z = 0;
  float vx = 0, vy = 0, vz = 0;        // how fast it moves from there, m/s
  float rpm = 0, load = 0, speed = 0;  // speed: m/s over the road
  float wet = 0;                       // the road there (TyreContact::wet)
  int surface = 0;                     // under its wheels (TyreContact::surface); -1: off the ground
  bool fuelCut = false, held = false, running = false, on = false;  // (DirectVoice::set)
  TyreContact tyres[4];                // sliding (their rolling is `speed`'s)
  Blow blow;
  Vent vent;                           // its turbo's blow-off valve
  EchoSet echoes;                      // off the walls: each from the listener too
};
constexpr int kMaxOthers = 8;
struct OtherCarsState {
  OtherCar car[kMaxOthers];
  Landings landings;  // of pieces of any car, this one's too
};

// The other cars in a race: each a DirectVoice behind a length of air. Its sound falls as 1/r, takes r/c to arrive (so its
// pitch rises coming and falls going), loses its highs to the air, and reaches two ears.
class OtherCars {
 public:
  explicit OtherCars(float fs);
  void setTable(int i, std::shared_ptr<const DirectTable>);  // any one non-RT thread; a table stays until this object goes
  void write(const OtherCarsState& s) { in_.write(s); }      // the same thread
  void process(float* L, float* R, int n);                   // RT thread; writes
 private:
  struct Path {
    DirectVoice voice;
    Tyres tyres;  // squeal and scrub, as the player's own
    Crash crash;
    VentJet jet;
    Vent vent;  // smoothed
    float bay = 0;  // the bonnet's low-pass on it
    uint32_t rng = 1;
    Echoes echoes;
    Blow blow;  // the last told of (a paused race tells nothing, and must not sound it again)
    AirPath air;
    bool on = false;
    Path(float fs, uint32_t seed) : voice(fs, seed), tyres(fs), crash(fs), rng(seed * 747796405u + 1u), echoes(fs), air(fs) {}
  };
  float fs_;
  std::vector<Path> path_;
  std::atomic<const DirectTable*> table_[kMaxOthers] = {};
  std::vector<std::shared_ptr<const DirectTable>> kept_;
  TripleBuffer<OtherCarsState> in_;
  OtherCarsState st_;
  std::vector<float> dry_;
  Clatter clatter_;
};

}  // namespace es
