#include "es/Direct.h"
#include "es/Fft.h"
#include "es/layers/Rolling.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace es {

namespace {
constexpr float kPi = float(M_PI), kC = 343.f, kHead = 0.0875f, kBonnet = 0.316f;
constexpr unsigned kLine = 1u << 16;  // samples of air: 468 m at 48 kHz
constexpr int kStep = 64;             // how often a path's delay and gain are set anew
constexpr char kMagic[8] = {'E', 'S', 'D', 'I', 'R', '0', '0', '1'};
constexpr char kMagicHeld[8] = {'E', 'S', 'D', 'I', 'R', '0', '0', '2'};  // the same, and `held` after the rest

// four-point interpolation in a closed cycle
inline float loopAt(const float* t, int size, float p) {
  const int i = int(p);
  const float f = p - float(i);
  const float a = t[(i - 1) & (size - 1)], b = t[i & (size - 1)], c = t[(i + 1) & (size - 1)], d = t[(i + 2) & (size - 1)];
  return b + 0.5f * f * (c - a + f * (2.f * a - 5.f * b + 4.f * c - d + f * (3.f * (b - c) + d - a)));
}
}  // namespace

// ---- the table on disk: each node's orders as 16-bit parts of its largest

bool DirectTable::save(const std::string& path) const {
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return false;
  auto put = [&](const void* p, size_t n) { return std::fwrite(p, 1, n, f) == n; };
  const uint32_t nr = uint32_t(rpm.size()), nl = uint32_t(load.size());
  bool ok = put(held.empty() ? kMagic : kMagicHeld, 8) && put(&source, 4) && put(&nr, 4) && put(&nl, 4) && put(rpm.data(), nr * 4) && put(load.data(), nl * 4);
  auto one = [&](const DirectNode& n) {
    float peak = 1e-12f;
    for (const auto& c : n.order) peak = std::max({peak, std::fabs(c.real()), std::fabs(c.imag())});
    std::vector<int16_t> q;
    for (const auto& c : n.order) { q.push_back(int16_t(std::lround(32767.f * c.real() / peak))); q.push_back(int16_t(std::lround(32767.f * c.imag() / peak))); }
    const uint32_t k = uint32_t(n.order.size());
    ok = ok && put(&k, 4) && put(&peak, 4) && put(q.data(), q.size() * 2) && put(n.noise.data(), sizeof n.noise) && put(n.gate.data(), sizeof n.gate) && put(&n.wander, 4) && put(&n.wanderKeep, 4);
  };
  for (const DirectNode& n : node) one(n);
  for (const DirectNode& n : held) one(n);
  return std::fclose(f) == 0 && ok;
}

std::shared_ptr<const DirectTable> DirectTable::read(const std::string& path) {
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) return nullptr;
  auto t = std::make_shared<DirectTable>();
  auto get = [&](void* p, size_t n) { return std::fread(p, 1, n, f) == n; };
  char magic[8];
  uint32_t nr = 0, nl = 0;
  bool ok = get(magic, 8) && (!std::memcmp(magic, kMagic, 8) || !std::memcmp(magic, kMagicHeld, 8)) && get(&t->source, 4) && get(&nr, 4) && get(&nl, 4) && nr >= 2 && nr <= 256 && nl >= 2 && nl <= 32;
  if (ok) {
    t->rpm.resize(nr); t->load.resize(nl); t->node.resize(size_t(nr) * nl);
    ok = get(t->rpm.data(), nr * 4) && get(t->load.data(), nl * 4);
    for (size_t i = 1; ok && i < nr; ++i) ok = t->rpm[i] > t->rpm[i - 1];
    for (size_t i = 1; ok && i < nl; ++i) ok = t->load[i] > t->load[i - 1];
    ok = ok && t->rpm[0] > 0.f;
    if (magic[7] == kMagicHeld[7]) t->held.resize(nr);
  }
  for (size_t i = 0; ok && i < t->node.size() + t->held.size(); ++i) {
    uint32_t k = 0;
    float peak = 0;
    ok = get(&k, 4) && k < 1024 && get(&peak, 4) && std::isfinite(peak);
    if (!ok) break;
    std::vector<int16_t> q(2 * k);
    DirectNode& n = i < t->node.size() ? t->node[i] : t->held[i - t->node.size()];
    ok = get(q.data(), q.size() * 2) && get(n.noise.data(), sizeof n.noise) && get(n.gate.data(), sizeof n.gate) && get(&n.wander, 4) && get(&n.wanderKeep, 4);
    for (uint32_t j = 0; j < k; ++j) n.order.push_back({peak * float(q[2 * j]) / 32767.f, peak * float(q[2 * j + 1]) / 32767.f});
  }
  std::fclose(f);
  return ok ? t : nullptr;
}

// ---- one engine

DirectVoice::DirectVoice(float fs, uint32_t seed) : fs_(fs), rng_(seed * 2654435761u + 1u) {
  for (int k = 0; k < 2; ++k) { cycle_[k].assign(kCycle, 0.f); noise_[k].assign(2 * kHop, 0.f); road_[k].assign(2 * kHop, 0.f); }
  re_.assign(kCycle, 0.f); im_.assign(kCycle, 0.f);
  window_.resize(2 * kHop);
  for (int i = 0; i < 2 * kHop; ++i) window_[size_t(i)] = std::sin(kPi * (float(i) + 0.5f) / float(2 * kHop));
}

float DirectVoice::gauss() {  // (near enough: the sum of twelve)
  float s = -6.f;
  for (int i = 0; i < 12; ++i) { rng_ = rng_ * 1664525u + 1013904223u; s += float(rng_ >> 8) / 16777216.f; }
  return s;
}

// the next hop's cycle and noise, for where the engine is now
void DirectVoice::build() {
  const DirectTable& t = *table_;
  now_ ^= 1;
  std::vector<float>& cyc = cycle_[now_];
  // where this is in the grid: four nodes and their shares (the closed throttle is its own row)
  const float rpm = std::clamp(rpm_, t.rpm.front(), t.rpm.back());
  size_t r = 1;
  while (r + 1 < t.rpm.size() && t.rpm[r] < rpm) ++r;
  const float fr = (rpm - t.rpm[r - 1]) / (t.rpm[r] - t.rpm[r - 1]);
  const float ld = std::clamp(load_, t.load[1], t.load.back());
  size_t l = std::min<size_t>(2, t.load.size() - 1);
  while (l + 1 < t.load.size() && t.load[l] < ld) ++l;
  const float fl = l > 1 ? std::clamp((ld - t.load[l - 1]) / (t.load[l] - t.load[l - 1]), 0.f, 1.f) : 1.f;
  // (a cut or a return of fuel takes an engine a cycle or two to feel: over about 40 ms)
  const float ease = std::min(1.f, float(kHop) / (0.025f * fs_));
  const bool held = held_ && !t.held.empty();
  cutMix_ += (((cut_ || held_) && !held ? 1.f : 0.f) - cutMix_) * ease;
  heldMix_ += ((held ? 1.f : 0.f) - heldMix_) * ease;
  if (t.held.empty()) heldMix_ = 0.f;
  struct Part { const DirectNode* n; float w; } part[8];
  int parts = 0;
  auto add = [&](size_t li, float w) {
    if (w < 1e-3f) return;
    part[parts++] = {&t.at(li, r - 1), w * (1.f - fr)};
    part[parts++] = {&t.at(li, r), w * fr};
  };
  add(l - (l > 1 ? 1 : 0), (1.f - fl) * (1.f - cutMix_ - heldMix_));
  add(l, fl * (1.f - cutMix_ - heldMix_));
  add(0, cutMix_);
  if (heldMix_ >= 1e-3f) {
    part[parts++] = {&t.held[r - 1], heldMix_ * (1.f - fr)};
    part[parts++] = {&t.held[r], heldMix_ * fr};
  }
  // orders. Between loads at one speed they blend as they are: at light load the gas runs back into the cylinder as the valve
  // opens and at more it bursts out, so between the two the pulse truly passes through nothing. Between speeds the strengths
  // are blended apart from the phases, which the pipes turn: two that disagree there must not cancel
  std::fill(re_.begin(), re_.end(), 0.f);
  std::fill(im_.begin(), im_.end(), 0.f);
  const float turn = std::max(rpm_, 1.f) / 120.f;  // cycles a second
  const size_t top = std::min<size_t>(kCycle / 2 - 1, size_t(0.45f * fs_ / turn));
  size_t most = 0;
  for (int i = 0; i < parts; ++i) most = std::max(most, part[i].n->order.size());
  for (size_t k = 0; k < std::min(most, top); ++k) {
    std::complex<float> at[2] = {};
    for (int i = 0; i < parts; ++i)
      if (k < part[i].n->order.size()) at[i & 1] += part[i].w * part[i].n->order[k];
    const std::complex<float> sum = at[0] + at[1];
    const float mag = std::sqrt(std::norm(at[0])) + std::sqrt(std::norm(at[1]));
    const float have = std::sqrt(std::norm(sum));
    if (have < 1e-12f) continue;
    // x(p) = Re sum c e^{2 pi i k p}: half of it at k, half mirrored; fft's inverse divides by the size
    const float g = 0.5f * float(kCycle) * mag / have;
    re_[k + 1] = g * sum.real(); im_[k + 1] = g * sum.imag();
    re_[kCycle - k - 1] = g * sum.real(); im_[kCycle - k - 1] = -g * sum.imag();
  }
  fft(re_.data(), im_.data(), kCycle, true);
  std::copy(re_.begin(), re_.end(), cyc.begin());
  // noise: a frame of random phases with the bands' strengths; frames overlap by half
  constexpr int N = 2 * kHop;
  float band[kDirectBands] = {};
  for (int b = 0; b < kDirectBands; ++b) {
    for (int i = 0; i < parts; ++i) band[b] += part[i].w * part[i].n->noise[size_t(b)] * part[i].n->noise[size_t(b)];
  }
  for (int g = 0; g < kDirectGate; ++g) {
    float e = 0, w = 0;
    for (int i = 0; i < parts; ++i) { e += part[i].w * part[i].n->gate[size_t(g)]; w += part[i].w; }
    gate_[now_][size_t(g)] = w > 0.f ? e / w : 1.f;
  }
  std::fill(re_.begin(), re_.begin() + N, 0.f);
  std::fill(im_.begin(), im_.begin() + N, 0.f);
  const float bin = fs_ / float(N);
  for (int b = 0; b < kDirectBands; ++b) {
    const float lo = directBandHz(b) * 0.8909f, hi = std::min(directBandHz(b) * 1.1225f, 0.49f * fs_);
    // (the lowest bands are narrower than a bin: they share the nearest)
    const int k0 = std::max(1, int(std::ceil(lo / bin))), k1 = std::max(k0, int(std::ceil(hi / bin)) - 1);
    const float a = std::sqrt(2.f * band[b] / float(k1 - k0 + 1)) * 0.5f * float(N);
    // the tyres: an octave's power in three thirds; pressure at 1 m is the power less 8 dB, over a hard plane
    // (b = 3, 6, ... are the octaves' middles; between two of them the level slopes from one to the other)
    float roll = 0.f;
    if (speed_ > 0.5f && surface_ >= 0 && b >= 2 && b < 2 + 3 * Rolling::kBands) {
      const float o = std::clamp(float(b - 3) / 3.f, 0.f, float(Rolling::kBands - 1));
      const int o0 = std::min(int(o), Rolling::kBands - 2);
      const float d0 = Rolling::powerDb(o0, speed_, surface_, wet_), d1 = Rolling::powerDb(o0 + 1, speed_, surface_, wet_);
      roll = 2e-5f * std::pow(10.f, (d0 + (d1 - d0) * (o - float(o0)) - 8.f - 4.77f) / 20.f) * std::sqrt(2.f / float(k1 - k0 + 1)) * 0.5f * float(N);
    }
    for (int k = k0; k <= k1 && k < N / 2; ++k) {
      rng_ = rng_ * 1664525u + 1013904223u;
      const float ph = 2.f * kPi * float(rng_ >> 8) / 16777216.f;
      rng_ = rng_ * 1664525u + 1013904223u;
      const float ph2 = 2.f * kPi * float(rng_ >> 8) / 16777216.f;
      const float ar = a * std::cos(ph), ai = a * std::sin(ph), br = roll * std::cos(ph2), bi = roll * std::sin(ph2);
      // two real sounds in one transform: the engine's comes out as its real part, the road's as its imaginary
      re_[size_t(k)] += ar - bi; im_[size_t(k)] += ai + br;
      re_[size_t(N - k)] += ar + bi; im_[size_t(N - k)] += br - ai;
    }
  }
  fft(re_.data(), im_.data(), size_t(N), true);
  std::copy(re_.begin(), re_.begin() + N, noise_[now_].begin());
  std::copy(im_.begin(), im_.begin() + N, road_[now_].begin());
  // the crank runs ahead and behind as each firing is a little stronger or weaker
  float far = 0, keep = 0;
  for (int i = 0; i < parts; ++i) { far += part[i].w * part[i].n->wander; keep += part[i].w * part[i].n->wanderKeep; }
  const float left = std::pow(std::clamp(keep, 0.01f, 0.95f), turn * float(kHop) / fs_);
  wander_ = left * wander_ + std::sqrt(1.f - left * left) * far * gauss();
  slip_[0] = slip_[1];
  slip_[1] += 0.5f * (wander_ - slip_[1]);
  inc_ = incTo_;
  incTo_ = turn / fs_;
  if (inc_ <= 0.f) inc_ = incTo_;
}

void DirectVoice::process(float* out, int n) {
  if (!table_) { std::fill(out, out + n, 0.f); return; }
  const float to = run_ ? 1.f : 0.f, k = 1.f - std::exp(-1.f / (0.05f * fs_));
  for (int i = 0; i < n; ++i) {
    if (left_ == 0) { build(); left_ = kHop; }
    const int at = kHop - left_;
    const float x = (float(at) + 0.5f) / float(kHop);
    phase_ += double(inc_ + (incTo_ - inc_) * x);
    if (phase_ >= 1.) phase_ -= 1.;
    const double turned = phase_ + double(slip_[0] + (slip_[1] - slip_[0]) * x) + 1.;
    const float share = float(turned - std::floor(turned)), p = share * float(kCycle);
    const float a = loopAt(cycle_[now_ ^ 1].data(), kCycle, p), b = loopAt(cycle_[now_].data(), kCycle, p);
    const int g = int(share * float(kDirectGate)) & (kDirectGate - 1);
    // (two noises that know nothing of each other cross at equal power, two like cycles at equal height)
    const float w = window_[size_t(at)] * noise_[now_][size_t(at)] * gate_[now_][size_t(g)] +
                    window_[size_t(at + kHop)] * noise_[now_ ^ 1][size_t(at + kHop)] * gate_[now_ ^ 1][size_t(g)];
    level_ += k * (to - level_);
    const float road = window_[size_t(at)] * road_[now_][size_t(at)] + window_[size_t(at + kHop)] * road_[now_ ^ 1][size_t(at + kHop)];
    out[i] = level_ * (a + (b - a) * x + w) + road;
    --left_;
  }
}

// ---- the other cars

OtherCars::OtherCars(float fs) : fs_(fs), clatter_(fs) {
  headK_ = std::tan(kC / kHead / fs);  // the head's corner, as Listener has it
  headA1_ = (headK_ - 1.f) / (headK_ + 1.f);
  path_.reserve(kMaxOthers);
  for (int i = 0; i < kMaxOthers; ++i) { path_.emplace_back(fs, uint32_t(i + 1)); path_.back().line.assign(kLine, 0.f); }
  dry_.assign(kStep, 0.f);
}

void OtherCars::setTable(int i, std::shared_ptr<const DirectTable> t) {
  if (i < 0 || i >= kMaxOthers) return;
  table_[i].store(t.get(), std::memory_order_release);
  if (t && std::find(kept_.begin(), kept_.end(), t) == kept_.end()) kept_.push_back(std::move(t));
}

void OtherCars::process(float* L, float* R, int n) {
  in_.read(st_);
  std::fill(L, L + n, 0.f);
  std::fill(R, R + n, 0.f);
  for (int off = 0; off < n; off += kStep) {
    const int len = std::min(kStep, n - off);
    for (int i = 0; i < kMaxOthers; ++i) {
      Path& p = path_[size_t(i)];
      const OtherCar& c = st_.car[i];
      const DirectTable* t = table_[i].load(std::memory_order_acquire);
      const bool on = c.on && t;
      if (!on && p.fade < 1e-4f) { p.on = false; continue; }
      if (on && !p.on) { p.on = p.fresh = true; std::fill(p.line.begin(), p.line.end(), 0.f); p.crash.hush(); p.echoes.hush(); }
      const float to[3] = {c.x, c.y, c.z};
      // a cut to another camera: not a car crossing 40 m in a frame, but a new place to listen from
      if (std::hypot(to[0] - p.to[0], to[1] - p.to[1], to[2] - p.to[2]) > 40.f) p.fresh = true;
      const float k = p.fresh ? 1.f : 1.f - std::exp(-float(len) / (0.03f * fs_));
      for (int j = 0; j < 3; ++j) { p.to[j] = to[j]; p.mid[j] += k * (to[j] - p.mid[j]); p.at[j] += k * (p.mid[j] - p.at[j]); }
      const float r = std::max(1.5f, std::hypot(p.at[0], p.at[1], p.at[2]));
      p.gainTo = std::sqrt(0.5f) / r;
      for (int e = 0; e < 2; ++e) {
        const float th = std::acos(std::clamp((e == 0 ? p.at[1] : -p.at[1]) / r, -1.f, 1.f));
        const float round = th < 0.5f * kPi ? -std::cos(th) : th - 0.5f * kPi;
        p.delayTo[e] = std::clamp(double((r + kHead * round) / kC * fs_), 2., double(kLine - 2 * kStep));
        const float alpha = 1.05f + 0.95f * std::cos(th * 1.2f);
        p.b0[e] = (headK_ + alpha) / (headK_ + 1.f);
        p.b1[e] = (headK_ - alpha) / (headK_ + 1.f);
      }
      // the air: 29.7 dB a km at 4 kHz (ISO 9613-1, 20 C, 50% damp), as one pole with that loss there
      const float corner = 4000.f / std::sqrt(std::max(std::pow(10.f, 0.00297f * r) - 1.f, 0.02f));
      p.air = std::exp(-2.f * kPi * std::min(corner, 0.45f * fs_) / fs_);
      if (p.fresh) { p.fresh = false; p.fade = 0.f; p.gain = p.gainTo; for (int e = 0; e < 2; ++e) p.delay[e] = p.delayTo[e]; }
      p.voice.setTable(t ? t : nullptr);
      p.voice.set(c.rpm, c.load, c.fuelCut, c.running && on, c.held);
      p.voice.setRoad(on ? c.speed : 0.f, c.surface, c.wet);
      p.voice.process(dry_.data(), len);
      if (on) p.blow = c.blow;
      // the game tells of the valve once a frame: evened out over 8 ms
      const float vk = 1.f - std::exp(-float(len) / (0.008f * fs_));
      const Vent to2 = on ? c.vent : Vent{};
      p.vent.kgS += vk * (to2.kgS - p.vent.kgS);
      p.vent.chargePa += vk * (to2.chargePa - p.vent.chargePa);
      if (p.vent.kgS < 1e-5f) p.vent.kgS = 0.f;
      const float bayK = 1.f - std::exp(-2.f * kPi * 1200.f / fs_);  // (what an engine bay lets out: Listener's)
      const bool vents = p.vent.kgS > 0.f || !p.jet.silent();
      if (vents) p.jet.set(p.vent, fs_);
      const bool slide = on && !p.tyres.silent(c.tyres);
      for (int s = 0; s < len; ++s) {
        if (slide) {
          p.tyres.next(c.tyres);
          for (int k = 0; k < 4; ++k) dry_[size_t(s)] += p.tyres.pointOut(k);
        }
        p.crash.next(p.blow);
        if (vents) {
          p.rng = p.rng * 1664525u + 1013904223u;
          p.bay += bayK * (p.jet.next((float(p.rng >> 8) / 8388608.f - 1.f) * 1.732f) - p.bay);
          dry_[size_t(s)] += kBonnet * p.bay;
        }
        dry_[size_t(s)] += p.crash.pointOut(0);
      }
      const float fk = 1.f - std::exp(-1.f / (0.03f * fs_));
      p.echoes.set(on ? c.echoes : EchoSet{}, 0.f, 0.f, 0.f);
      for (int s = 0; s < len; ++s) {
        p.echoes.step(p.fade * dry_[size_t(s)], L[off + s], R[off + s]);
        const unsigned w = (w_ + unsigned(s)) & (kLine - 1);
        p.line[w] = dry_[size_t(s)];
        p.fade += fk * ((on ? 1.f : 0.f) - p.fade);
        const float x = float(s + 1) / float(len), g = p.fade * (p.gain + (p.gainTo - p.gain) * x);
        for (int e = 0; e < 2; ++e) {
          const double d = p.delay[e] + (p.delayTo[e] - p.delay[e]) * double(x);
          const int di = int(d);
          const float f = float(d - di);
          const float a = p.line[(w - unsigned(di)) & (kLine - 1)], b = p.line[(w - unsigned(di) - 1) & (kLine - 1)];
          p.lp[e] = (1.f - p.air) * (g * (a + (b - a) * f)) + p.air * p.lp[e] + 1e-18f;
          p.y[e] = p.b0[e] * p.lp[e] + p.b1[e] * p.x[e] - headA1_ * p.y[e];
          p.x[e] = p.lp[e];
          (e == 0 ? L : R)[off + s] += p.y[e];
        }
      }
      p.gain = p.gainTo;
      for (int e = 0; e < 2; ++e) p.delay[e] = p.delayTo[e];
    }
    w_ = (w_ + unsigned(len)) & (kLine - 1);
  }
  clatter_.process(st_.landings, L, R, n);
}

}  // namespace es
