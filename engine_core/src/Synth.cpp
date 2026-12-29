#include "es/Synth.h"
#include "es/AirPath.h"
#include "es/Broadcast.h"
#include "es/Direct.h"
#include "es/ExhaustHeat.h"
#include "es/layers/Block.h"
#include "es/layers/Combustion.h"
#include "es/layers/Crash.h"
#include "es/layers/Gearbox.h"
#include "es/layers/Intake.h"
#include "es/layers/Supercharger.h"
#include "es/layers/Turbo.h"
#include "es/layers/Motor.h"
#include "es/layers/Rolling.h"
#include "es/layers/Splash.h"
#include "es/layers/Structure.h"
#include "es/layers/Tyres.h"
#include "es/layers/Rain.h"
#include "es/layers/Wind.h"
#include <algorithm>
#include <chrono>
#include <cmath>

namespace es {

struct Synth::Instance {
  std::shared_ptr<const CarConfig> cfg;
  std::unique_ptr<Vehicle> vehicle;
  Structure* structure = nullptr;  // heard past the listener
  Rain* rain = nullptr;            // likewise
  Crash* crash = nullptr;          // likewise, in the cabin
  const Combustion* comb = nullptr;  // its crank torque turns the vehicle's crank
  std::unique_ptr<Network> net;
  std::vector<std::unique_ptr<Layer>> layers;
  std::unique_ptr<Listener> listener;
  std::unique_ptr<Echoes> echoes;
  std::unique_ptr<AirPath> air;    // to a listener beside the road (Beside)
  bool beside = false;
  std::unique_ptr<Broadcast> broadcast;
  std::vector<float> src;  // per listener source, this sample
  size_t firstLayer = 0;
  int listenerPos = -1;
  float ear[3] = {};
  float headerK = 500.f, tailK = 350.f;
};

namespace {
using Clock = std::chrono::steady_clock;
constexpr int kMaxBlock = 4096;
}

Synth::Synth(float fs, int oversample) : fs_(fs), os_(oversample), fadeLen_(int(0.05f * fs)) {
  limitBack_ = 1.f - std::exp(-1.f / (0.25f * fs));
  scratchL_.assign(kMaxBlock, 0.f);
  scratchR_.assign(kMaxBlock, 0.f);
  othersL_.assign(kMaxBlock, 0.f);
  othersR_.assign(kMaxBlock, 0.f);
}

Synth::~Synth() {
  delete current_;
  delete fading_;
  delete incoming_.load();
  delete retired_.load();
}

const char* Synth::layerName(int i) {
  switch (i) {
    case 0: return "combustion";
    case 1: return "block";
    case 2: return "intake";
    case 3: return "turbo";
    case 4: return "tyres";
    case 5: return "motor";
    case 6: return "wind";
    case 7: return "rolling";
    case 8: return "structure";
    case 9: return "crash";
    case 10: return "rain";
    case 11: return "gearbox";
    case 12: return "splash";
    case 13: return "supercharger";
    default: return "?";
  }
}

void Synth::setLayer(int i, const LayerControl& c) {
  if (i < 0 || i >= kMaxLayers) return;
  LayerSwitch& l = layerCtl_[i];
  l.muted.store(c.muted);
  l.solo.store(c.solo);
  l.level.store(c.level);
}

void Synth::requestConfig(std::shared_ptr<const CarConfig> c) {
  std::lock_guard<std::mutex> lk(pendingMu_);
  pending_ = std::move(c);
}

void Synth::pollConfig() {
  if (Instance* r = retired_.exchange(nullptr)) delete r;
  std::shared_ptr<const CarConfig> cfg;
  {
    std::lock_guard<std::mutex> lk(pendingMu_);
    if (!pending_ || incoming_.load()) return;  // one swap at a time
    cfg = std::move(pending_);
  }
  auto inst = std::make_unique<Instance>();
  inst->cfg = cfg;
  inst->vehicle = std::make_unique<Vehicle>(cfg->engine, cfg->car, fs_, cfg->turbo);
  inst->vehicle->setManifoldVolume(cfg->intake.plenumVolume);
  // carry the driving state across, from the last meters seen
  swapState_.read(lastState_);
  if (lastState_.rpm > 0 || lastState_.speedMs > 0)
    inst->vehicle->reset(lastState_.rpm, lastState_.speedMs, lastState_.running, lastState_.gear);
  NetworkOptions netOpt;
  netOpt.turbine = cfg->turbo.fitted;
  inst->net = Network::build(cfg->engine, cfg->exhaust, fs_, os_, netOpt);
  auto comb = std::make_unique<Combustion>(cfg->engine, fs_, cfg->combustion, cfg->exhaust);
  const Combustion* combPtr = comb.get();
  inst->comb = combPtr;
  inst->layers.push_back(std::move(comb));                                   // 0: owns the exhaust's open ends
  inst->layers.push_back(std::make_unique<Block>(cfg->engine, fs_, combPtr)); // 1: reads cylinder pressure
  auto intake = std::make_unique<Intake>(cfg->engine, cfg->intake, fs_, os_, combPtr);
  Intake* intakePtr = intake.get();
  inst->layers.push_back(std::move(intake));  // 2: own network
  inst->layers.push_back(std::make_unique<Turbo>(cfg->turbo, cfg->intake, fs_, intakePtr));  // 3: feeds 0 and 2
  inst->layers.push_back(std::make_unique<Tyres>(fs_));  // 4: point sources; silent without an outside physics
  inst->layers.push_back(std::make_unique<Motor>(cfg->engine, fs_));  // 5: silent without a motor
  inst->layers.push_back(std::make_unique<Wind>(fs_));  // 6: silent without an outside physics
  inst->layers.push_back(std::make_unique<Rolling>(fs_));  // 7: likewise
  auto structure = std::make_unique<Structure>(cfg->engine, fs_, cfg->engine.motor.fitted ? nullptr : combPtr);  // 8: reads the engine's forces
  inst->structure = structure.get();
  inst->layers.push_back(std::move(structure));
  auto crash = std::make_unique<Crash>(fs_);  // 9: silent without an outside physics
  inst->crash = crash.get();
  inst->layers.push_back(std::move(crash));
  auto rain = std::make_unique<Rain>(fs_);  // 10: likewise
  inst->rain = rain.get();
  inst->layers.push_back(std::move(rain));
  inst->layers.push_back(std::make_unique<Gearbox>(cfg->engine, cfg->car, fs_));  // 11: silent with a motor
  inst->layers.push_back(std::make_unique<Splash>(fs_));  // 12: silent without an outside physics
  inst->layers.push_back(std::make_unique<Supercharger>(cfg->engine, fs_, intakePtr));  // 13: feeds 2
  inst->firstLayer = cfg->engine.motor.fitted ? 4 : 0;  // (an electric car has no engine to run)
  std::vector<RadiatorTap> points;
  for (auto& ly : inst->layers)
    for (int p = 0; p < ly->pointCount(); ++p) points.push_back(ly->pointTap(p));
  inst->listener = std::make_unique<Listener>(*inst->net, fs_, points);
  inst->echoes = std::make_unique<Echoes>(fs_);
  inst->air = std::make_unique<AirPath>(fs_);
  inst->broadcast = std::make_unique<Broadcast>(fs_);
  inst->src.assign(inst->listener->sourceCount(), 0.f);
  incoming_.store(inst.release(), std::memory_order_release);
}

void Synth::runInstance(Instance& I, float* L, float* R, int n, const Controls& c, Meters& m) {
  if (I.listenerPos != listener_.load()) {
    I.listenerPos = listener_.load();
    I.listener->setPosition(ListenerPos(I.listenerPos));
  }
  if (I.ear[0] != ear_[0].load() || I.ear[1] != ear_[1].load() || I.ear[2] != ear_[2].load()) {
    for (int k = 0; k < 3; ++k) I.ear[k] = ear_[k].load();
    I.listener->setEar(I.ear[0], I.ear[1], I.ear[2]);
  }
  I.listener->setClosed(closed_.load());
  I.listener->setOpen(open_.load());
  I.structure->setCar(mounts_.load(), bushes_.load(), closed_.load());
  const bool shut = closed_.load();  // (no roof: the rain on the car is heard past the open air)
  const float seat = I.listenerPos == int(ListenerPos::Cabin) ? 1.f : 0.f;
  I.vehicle->setControls(c);
  bool anySolo = false;
  for (int i = 0; i < (int)I.layers.size(); ++i) anySolo = anySolo || layerCtl_[i].solo.load();
  for (int i = 0; i < (int)I.layers.size(); ++i) {
    I.layers[i]->muted = layerCtl_[i].muted.load() || (anySolo && !layerCtl_[i].solo.load());
    I.layers[i]->level = layerCtl_[i].level.load();
  }
  // a layer's outputs stay open while it, or any layer feeding its network, is audible
  float outGain[kMaxLayers] = {};
  for (int i = 0; i < (int)I.layers.size(); ++i) {
    outGain[i] = I.layers[i]->gate();
    for (int j = 0; j < (int)I.layers.size(); ++j)
      if (I.layers[j]->feeds(i)) outGain[i] = std::max(outGain[i], I.layers[j]->gate() > 0.f ? 1.f : 0.f);
  }
  // exhaust gas temperature follows load and rpm with a slow lag (DESIGN §5.3)
  {
    const auto& s = I.vehicle->state();
    const float target = !s.running ? 300.f : s.fuelCut ? kFuelCutExhaustK : exhaustGasK(s.rpm, s.load);
    const float k = float(n) / fs_ / heatLag_.load();
    I.headerK += (target - I.headerK) * std::min(k, 1.f);
    I.tailK = 300.f + 0.45f * (I.headerK - 300.f);
    I.net->setGasTemperature(I.headerK, I.tailK);
  }
  const bool beside = c.external && c.beside.on;
  if (beside && !I.beside) { I.air->clear(); I.broadcast->clear(); }
  if (beside) I.broadcast->setNear(c.beside.near);
  I.beside = beside;
  if (beside) I.echoes->set(c.echoes, 0.f, 0.f, 0.f);
  else I.echoes->set(c.external ? c.echoes : EchoSet{}, I.listener->at()[0], I.listener->at()[1], I.listener->at()[2]);
  const float seatNow = beside ? 0.f : seat;
  double layerNs[kMaxLayers] = {};
  double netNs = 0;
  for (int i = 0; i < n; ++i) {
    const EngineState& s = I.vehicle->step();
    const bool timed = (i & 15) == 0;
    for (size_t k = I.firstLayer; k < I.layers.size(); ++k) {
      Layer& ly = *I.layers[k];
      auto t0 = timed ? Clock::now() : Clock::time_point{};
      ly.pre(s, *I.net);  // always: other layers may read its state
      if (timed) layerNs[k] += std::chrono::duration<double, std::nano>(Clock::now() - t0).count() * 16;
    }
    if (I.firstLayer == 0) I.vehicle->setCrankTorque(I.comb->crankTorque());
    auto t1 = timed ? Clock::now() : Clock::time_point{};
    if (I.firstLayer == 0) I.net->tick();
    if (timed) netNs += std::chrono::duration<double, std::nano>(Clock::now() - t1).count() * 16;
    for (size_t k = I.firstLayer; k < I.layers.size(); ++k) I.layers[k]->post(s, *I.net);
    // sources: the exhaust's open ends (combustion's output), then point sources
    // network sources are already scaled by their layers' gates
    const float gNet = outGain[0] > 0.f && I.firstLayer == 0 ? 1.f : 0.f;
    int si = 0;
    for (int k = 0; k < I.net->radiatorCount(); ++k) I.src[si++] = gNet * I.net->radiated(k);
    for (size_t k = 0; k < I.layers.size(); ++k) {
      const Layer& ly = *I.layers[k];
      // a network-carrying output (intake) is scaled at its sources; points by their own gate
      const float gp = (k == 2) ? (outGain[k] > 0.f ? 1.f : 0.f) : ly.gate();
      for (int p = 0; p < ly.pointCount(); ++p) I.src[si++] = gp * ly.pointOut(p);
    }
    float l, r, backL = othersL_[size_t(i)], backR = othersR_[size_t(i)];
    const float all = I.listener->given(I.src.data());
    I.echoes->step(all, backL, backR);
    if (beside) {
      const int at = i % AirPath::kStep, len = std::min(AirPath::kStep, n - i + at);
      if (at == 0) {
        const float to[3] = {c.beside.x, c.beside.y, c.beside.z};
        const float vel[3] = {c.beside.vx, c.beside.vy, c.beside.vz};
        I.air->aim(to, len, vel);
      }
      I.air->step(all, true, float(at + 1) / float(len), backL, backR);
      if (at + 1 == len) I.air->done();
      I.broadcast->step(backL, backR);
      std::fill(I.src.begin(), I.src.end(), 0.f);
    }
    I.listener->process(I.src.data(), l, r, backL, backR);
    const float body = seatNow * (I.structure->atEar() + I.crash->atEar() + (shut ? I.rain->atEar() : 0.f));  // through the seat and floor, past the listener's air
    // the rain round it, from every side (shut in, a car's own roof drowns what little comes through)
    const float out = shut && seatNow > 0.f ? I.listener->letsIn() : 1.f;
    L[i] = l + body + out * I.rain->around(0);
    R[i] = r + body + out * I.rain->around(1);
  }
  m.state = I.vehicle->state();
  m.layerCount = int(I.layers.size());
  for (size_t k = 0; k < I.layers.size(); ++k) m.layerMicros[k] = layerNs[k] / 1000.0;
  m.networkMicros = netNs / 1000.0;
  m.clampedPipes = I.net->clampedPipes();
  m.headerK = I.headerK;
}

void Synth::process(float* L, float* R, int n) {
  auto tStart = Clock::now();
  controls_.read(ctl_);
  if (!fading_) {
    if (Instance* in = incoming_.exchange(nullptr, std::memory_order_acq_rel)) {
      if (current_) { fading_ = current_; fadePos_ = 0; }
      current_ = in;
    }
  }
  Meters m;
  if (!current_) {
    std::fill(L, L + n, 0.f);
    std::fill(R, R + n, 0.f);
    return;
  }
  for (int off = 0; off < n; off += kMaxBlock) {
    const int len = std::min(kMaxBlock, n - off);
    if (others_) others_->process(othersL_.data(), othersR_.data(), len);
    runInstance(*current_, L + off, R + off, len, ctl_, m);
    if (fading_) {
      Meters dummy;
      runInstance(*fading_, scratchL_.data(), scratchR_.data(), len, ctl_, dummy);
      for (int i = 0; i < len; ++i) {
        const float t = std::min(1.f, float(fadePos_ + i) / float(fadeLen_));
        const float gNew = std::sin(t * 0.5f * float(M_PI)), gOld = std::cos(t * 0.5f * float(M_PI));
        L[off + i] = L[off + i] * gNew + scratchL_[i] * gOld;
        R[off + i] = R[off + i] * gNew + scratchR_[i] * gOld;
      }
      fadePos_ += len;
      if (fadePos_ >= fadeLen_) {
        Instance* old = fading_;
        fading_ = nullptr;
        Instance* expected = nullptr;
        if (!retired_.compare_exchange_strong(expected, old)) fading_ = old, fadePos_ = fadeLen_;  // retry next block
      }
    }
  }
  const float before = lift_;
  if (adapts_.load()) {
    const float a = 1.f - std::exp(-2.f * float(M_PI) * 200.f / fs_), b = 1.f / (0.2f * fs_);
    for (int i = 0; i < n; ++i) {
      const float x = 0.5f * (L[i] + R[i]);
      quietLp_ += a * (x - quietLp_);
      quietMs_ += b * ((x - quietLp_) * (x - quietLp_) - quietMs_);
    }
    const float want = std::clamp(0.0252f / std::sqrt(std::max(quietMs_, 1e-12f)), 1.f, 10.f);  // (62 dB)
    lift_ += (want - lift_) * (1.f - std::exp(-float(n) / fs_ / (want < lift_ ? 0.05f : 2.f)));
  } else {
    lift_ = 1.f;
  }
  const float gain = masterGain_.load();
  float pl = 0, pr = 0;
  for (int i = 0; i < n; ++i) {
    const float g = gain * (before + (lift_ - before) * float(i + 1) / float(n));  // (in one line, so that it does not click)
    // a kerb in the cabin is 20 dB over the engine: past kLimit both ears are turned down together, at once, and
    // let back over a quarter of a second, so that the clip after it does not fold the engine's note into the kerb's
    const float most = std::max(std::fabs(L[i]), std::fabs(R[i])) * g;
    limit_ = std::min(1.f, limit_ + (1.f - limit_) * limitBack_);
    // (what is more than 20 dB over, a crash, is let into the clip by up to 9 dB, as a camera's microphone does: held to its
    // sharpest click it came out no louder than the engine)
    const float room = kLimit * std::pow(std::max(most / (10.f * kLimit), 1.f), 0.3f);
    if (most * limit_ > room) limit_ = room / most;
    L[i] = std::tanh(L[i] * g * limit_);
    R[i] = std::tanh(R[i] * g * limit_);
    pl = std::max(pl, std::fabs(L[i]));
    pr = std::max(pr, std::fabs(R[i]));
  }
  speech_.add(L, R, n, fs_, masterGain_.load() / 0.3f);  // (as loud against the car at any volume)
  hurt(L, R, n);
  m.peakL = pl;
  m.peakR = pr;
  m.blockMicros = std::chrono::duration<double, std::micro>(Clock::now() - tStart).count();
  meters_.write(m);
  swapState_.write(m.state);
}

// ears dulled by a blow: treble gone (down to 450 Hz) and 14 dB off the rest; and ringing, a tone of its own in each ear, near
// 5 kHz (such ringing is mostly matched above 3) and faint, 36 dB under full scale (its pitch and level: priors)
void Synth::hurt(float* L, float* R, int n) {
  const Hearing to = ctl_.hearing;
  if (to.dull <= 1e-4f && to.ring <= 1e-4f && dull_ <= 1e-3f && ring_ <= 1e-3f) { dull_ = ring_ = 0.f; return; }
  const float near_ = 1.f - std::exp(-1.f / (0.02f * fs_)), turn[2] = {5150.f / fs_, 5290.f / fs_};
  const float cut = 18000.f * std::pow(450.f / 18000.f, dull_), a = 1.f - std::exp(-2.f * float(M_PI) * cut / fs_);
  for (int i = 0; i < n; ++i) {
    dull_ += (to.dull - dull_) * near_;
    ring_ += (to.ring - ring_) * near_;
    const float quiet = 1.f - 0.8f * dull_, in = std::min(20.f * dull_, 1.f);
    for (int c = 0; c < 2; ++c) {
      float& x = c ? R[i] : L[i];
      muffle_[c] += a * (x - muffle_[c]);
      muffle_[2 + c] += a * (muffle_[c] - muffle_[2 + c]);
      ringAt_[c] += turn[c];
      if (ringAt_[c] >= 1.f) ringAt_[c] -= 1.f;
      x = (x + (muffle_[2 + c] - x) * in) * quiet + 0.016f * ring_ * std::sin(2.f * float(M_PI) * ringAt_[c]);
    }
  }
}

}  // namespace es
