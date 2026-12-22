#include "es/Network.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace es {

namespace {
constexpr int kMaxDelay = 1 << 14;  // samples at the internal rate
constexpr int kMaxPorts = 20;      // a 16-cylinder plenum has 17
PipeSpec chamberFor(float volume, float length) {
  return {length, std::sqrt(4.f * volume / (float(M_PI) * length))};
}
}  // namespace

int Network::addPipe(const PipeSpec& s, float frac, float lossMul) {
  const float L = std::max(s.length, 1e-4f), d = std::max(s.diameter, 1e-3f);
  const int maxD = std::min(kMaxDelay, int(L / wg::soundSpeed(250.f) * fsInt_) + 16);
  pipes_.emplace_back(L, d, fsInt_, maxD, lossMul);
  pipeFrac_.push_back(frac);
  return int(pipes_.size()) - 1;
}

int Network::addNode(Kind k, std::vector<Port> ports) {
  Node n;
  n.kind = k;
  n.ports = std::move(ports);
  nodes_.push_back(std::move(n));
  return int(nodes_.size()) - 1;
}

// Builds the topology described by DESIGN §5.2.
struct NetworkBuilder {
  Network& N;
  const ExhaustSpec& x;
  using Port = Network::Port;
  using Kind = Network::Kind;

  using Ups = std::vector<Port>;

  void absorb(int pipe, float db, float hz) {
    if (N.opt_.absorption) N.pipes_[pipe].setAbsorption(db, hz);
  }
  // Join the upstream port(s) to new pipes' A ends; returns their B ends.
  // Series elements still waiting for a reference impedance take the first new pipe's.
  Ups joinTo(Ups up, std::initializer_list<int> pipes) {
    for (auto& u : up) if ((u.lpHz > 0.f || u.hpHz > 0.f) && u.ref < 0) u.ref = *pipes.begin();
    Ups outs;
    for (int p : pipes) { up.push_back({p, true}); outs.push_back({p, false}); }
    N.addNode(Kind::Junction, up);
    return outs;
  }
  // A wide element (cat body, chamber). In 1D it reflects as a plain area step
  // at every frequency; a real one stops doing so above its first cross mode
  // (1.84·c/(π·D)), where the flow beams through. With the bypass on, a narrow
  // parallel path takes over above that frequency: a series compliance on the
  // bypass and a series inertance on the chamber form a crossover, referenced
  // to the inlet pipe's impedance.
  Ups wide(Ups up, PipeSpec ch, float frac, float loss, float absDb, float absHz) {
    const int c = N.addPipe(ch, frac, loss);
    absorb(c, absDb, absHz);
    if (!N.opt_.bypass || up.size() != 1) return joinTo(up, {c});
    const float din = 2.f * std::sqrt(N.pipes_[up[0].pipe].area() / float(M_PI));
    if (ch.diameter < 1.5f * din) return joinTo(up, {c});
    const float fc = 1.84f * wg::soundSpeed(500.f) / (float(M_PI) * ch.diameter);
    const int b = N.addPipe({ch.length, din}, frac, 1.f);
    absorb(b, absDb, absHz);
    Port cin{c, true}; cin.lpHz = fc; cin.ref = up[0].pipe;
    Port bin{b, true}; bin.hpHz = fc; bin.ref = up[0].pipe;
    Ups in = up; in.push_back(cin); in.push_back(bin);
    N.addNode(Kind::Junction, in);
    Port cout{c, false}; cout.lpHz = fc;
    Port bout{b, false}; bout.hpHz = fc;
    return {cout, bout};
  }

  // Chain from the upstream port to the outlet(s); creates the open ends.
  void chain(Port up0, float frac0, int outlets, float yOffset) {
    Ups p{up0};
    float f = frac0;
    auto step = [&](float df) { f = std::min(1.f, f + df); return f; };
    auto pipe = [&](PipeSpec s, float df, float loss = 1.f) { return N.addPipe(s, step(df), loss); };
    if (N.opt_.turbine) {
      // turbine housing: the wheel and nozzle as a series resistance set from the
      // turbo's operating point; the turbine's share of the whine enters here
      const int tp = pipe({0.12f, x.secondary.diameter * 1.3f}, 0.02f);
      Port tin{tp, true};
      tin.ctl = true;
      Ups in = p; in.push_back(tin);
      const int node = N.addNode(Kind::Junction, in);
      N.nodes_[node].inject = int(InjectPoint::Turbine);
      p = {{tp, false}};
    }
    if (x.cat) p = wide(p, x.catBody, step(0.08f), 6.f, 6.f, 1500.f);
    p = joinTo(p, {pipe(x.midPipe, 0.15f)});
    if (x.resonator) {
      // centre silencer: a perforated straight-through core in packing (the usual
      // car "resonator"); absorbs highs, barely reflects
      const int core = pipe({0.30f, x.midPipe.diameter * 1.05f}, 0.05f, 6.f);
      absorb(core, 40.f * 0.30f, 600.f);
      p = joinTo(p, {core});
      p = joinTo(p, {pipe({0.3f, x.midPipe.diameter}, 0.05f)});
    }
    const size_t mufflerNode = N.nodes_.size();  // the first node the muffler adds
    switch (x.muffler) {
      case Muffler::StraightThrough: {
        // perforated core in packing: absorption ~40 dB/m above ~500 Hz
        const int core = pipe({x.mufflerLength, x.midPipe.diameter * 1.05f}, 0.1f, 12.f);
        absorb(core, 40.f * x.mufflerLength, 500.f);
        p = joinTo(p, {core});
        break;
      }
      case Muffler::None:
        p = joinTo(p, {pipe({x.mufflerLength, x.midPipe.diameter}, 0.1f)});
        break;
      case Muffler::Chambered:
      case Muffler::TurboStyle: {
        const bool turbo = x.muffler == Muffler::TurboStyle;
        const float loss = turbo ? 5.f : 1.5f;
        const float absDb = turbo ? 10.f : 4.f, absHz = turbo ? 700.f : 1000.f;
        const auto ch = chamberFor(0.5f * x.mufflerVolume, 0.5f * x.mufflerLength);
        p = wide(p, ch, step(0.05f), loss, absDb, absHz);
        p = joinTo(p, {pipe({0.12f, x.midPipe.diameter * 0.9f}, 0.02f)});
        p = wide(p, ch, step(0.05f), loss, absDb, absHz);
        break;
      }
    }
    if (mufflerNode < N.nodes_.size()) N.nodes_[mufflerNode].inject = int(InjectPoint::Muffler);
    // outlets: one tailpipe, or split into two
    const size_t tailNode = N.nodes_.size();
    Ups tails;
    if (outlets <= 1) tails = joinTo(p, {N.addPipe(x.tailpipe, 1.f)});
    else tails = joinTo(p, {N.addPipe(x.tailpipe, 1.f), N.addPipe(x.tailpipe, 1.f)});
    N.nodes_[tailNode].inject = int(InjectPoint::Tailpipe);
    for (size_t i = 0; i < tails.size(); ++i) {
      int node = N.addNode(Kind::Open, {tails[i]});
      const float r = 0.5f * x.tailpipe.diameter;
      N.nodes_[node].open = int(N.opens_.size());
      N.opens_.emplace_back(r, N.fsInt_, wg::soundSpeed(400.f));
      N.radiators_.push_back(node);
      float y = yOffset + (tails.size() > 1 ? (i == 0 ? 0.12f : -0.12f) : 0.f);
      N.taps_.push_back({-2.2f, y, 0.3f});
    }
  }

  // Headers of the given cylinders merged into one port (end B of a pipe).
  Port collect(const std::vector<int>& cyls, bool fourTwoOne, int collectorNode[1]) {
    std::vector<Port> heads;
    for (int c : cyls) heads.push_back({headerPipe[c], false});
    if (fourTwoOne && heads.size() >= 4 && heads.size() % 2 == 0) {
      // pair cylinders half a cycle apart in this group's firing sequence
      std::vector<Port> secondaries;
      const size_t h = heads.size() / 2;
      for (size_t i = 0; i < h; ++i) {
        int sp = N.addPipe({x.secondary.length, x.headers[0].diameter * 1.15f}, 0.1f);
        N.addNode(Kind::Junction, {heads[orderIdx(cyls, i)], heads[orderIdx(cyls, i + h)], {sp, true}});
        secondaries.push_back({sp, false});
      }
      int out = N.addPipe({0.1f, x.secondary.diameter}, 0.15f);
      secondaries.push_back({out, true});
      collectorNode[0] = N.addNode(Kind::Junction, secondaries);
      return {out, false};
    }
    int out = N.addPipe(x.secondary, 0.1f);
    heads.push_back({out, true});
    collectorNode[0] = N.addNode(Kind::Junction, heads);
    return {out, false};
  }
  // index into `cyls` of the k-th cylinder of this group in firing order
  size_t orderIdx(const std::vector<int>& cyls, size_t k) {
    std::vector<std::pair<float, size_t>> t;
    for (size_t i = 0; i < cyls.size(); ++i) t.push_back({fire[cyls[i]], i});
    std::sort(t.begin(), t.end());
    return t[k].second;
  }

  std::vector<int> headerPipe;
  std::vector<float> fire;
};

std::unique_ptr<Network> Network::build(const EngineSpec& e, const ExhaustSpec& x, float fs,
                                        int oversample, NetworkOptions opt) {
  auto net = std::unique_ptr<Network>(new Network());
  Network& N = *net;
  N.opt_ = opt;
  N.fs_ = fs;
  N.os_ = std::max(1, oversample);
  N.fsInt_ = fs * N.os_;
  const int n = e.cylinders;
  N.valves_.assign(n, {});

  NetworkBuilder B{N, x, {}, firingAngles(e)};
  if ((int)B.fire.size() != n) B.fire.assign(n, 0.f);
  for (int c = 0; c < n; ++c) {
    PipeSpec h = c < (int)x.headers.size() ? x.headers[c]
                                           : (x.headers.empty() ? PipeSpec{0.5f, 0.04f} : x.headers.back());
    int p = N.addPipe(h, 0.f);
    B.headerPipe.push_back(p);
    N.valvePipe_.push_back(p);
    int node = N.addNode(Kind::Valve, {{p, true}});
    N.nodes_[node].valve = c;
  }

  const bool twoBanks = x.collector == Collector::PerBank &&
                        std::any_of(e.bank.begin(), e.bank.end(), [](int b) { return b == 1; });
  int collectorNode[1] = {-1};
  if (!twoBanks) {
    std::vector<int> all(n);
    for (int c = 0; c < n; ++c) all[c] = c;
    Port p = B.collect(all, x.collector == Collector::FourTwoOne, collectorNode);
    B.chain(p, 0.15f, x.outlets, 0.f);
  } else {
    std::vector<int> bank[2];
    for (int c = 0; c < n; ++c) bank[c < (int)e.bank.size() ? e.bank[c] : 0].push_back(c);
    Port bp[2];
    int cn[2][1];
    for (int b = 0; b < 2; ++b) bp[b] = B.collect(bank[b], false, cn[b]);
    collectorNode[0] = cn[0][0];
    // crossover between the two bank pipes
    if (x.crossover != Crossover::None) {
      int down[2] = {N.addPipe(x.secondary, 0.2f), N.addPipe(x.secondary, 0.2f)};
      if (x.crossover == Crossover::HPipe) {
        int cross = N.addPipe(x.crossPipe, 0.2f);
        N.addNode(Kind::Junction, {bp[0], {cross, true}, {down[0], true}});
        N.addNode(Kind::Junction, {bp[1], {cross, false}, {down[1], true}});
      } else {  // X: both banks meet, then split
        N.addNode(Kind::Junction, {bp[0], bp[1], {down[0], true}, {down[1], true}});
      }
      bp[0] = {down[0], false};
      bp[1] = {down[1], false};
    }
    if (x.outlets >= 2) {
      B.chain(bp[0], 0.25f, 1, 0.45f);
      B.chain(bp[1], 0.25f, 1, -0.45f);
    } else {
      int merged = N.addPipe(x.secondary, 0.25f);
      N.addNode(Kind::Junction, {bp[0], bp[1], {merged, true}});
      B.chain({merged, false}, 0.3f, 1, 0.f);
    }
  }
  if (collectorNode[0] >= 0) N.nodes_[collectorNode[0]].inject = int(InjectPoint::Collector);
  for (auto& p : N.pipes_) {
    p.setFiniteAmplitude(opt.steepening);
    // smooth to lightly rough steel at Re 1e4-1e5 (Moody): 0.02-0.03
    p.setFriction(opt.friction ? 0.025f : 0.f);
  }
  finishLosses(N, opt);
  N.finishBuild();
  N.setGasTemperature(800.f, 400.f, true);
  return net;
}

// Flow-separation loss on the narrow side of every area change. Borda-Carnot:
// ζ = (1−σ)² for a sudden expansion, ≈ 0.5·(1−σ) for a contraction (σ = area
// ratio, small/large); acoustic flow goes both ways, so the mean of the two.
void Network::finishLosses(Network& N, const NetworkOptions& opt) {
  for (auto& nd : N.nodes_) {
    if (nd.kind != Kind::Junction) continue;
    float total = 0.f;
    for (auto& p : nd.ports) total += N.pipes_[p.pipe].area();
    for (auto& p : nd.ports) {
      const float a = N.pipes_[p.pipe].area(), rest = total - a;
      if (opt.junctionLoss && a < rest) {
        const float s = a / rest;
        p.zeta = 0.5f * ((1.f - s) * (1.f - s) + 0.5f * (1.f - s));
      }
      if (p.zeta > 0.f || p.lpHz > 0.f || p.hpHz > 0.f || p.ctl) nd.elements = true;
    }
  }
}

void Network::finishBuild() {
  uAlpha_ = 1.f - std::exp(-1.f / (0.005f * fsInt_));  // 5 ms smoothing of |u|
  openUEff_.assign(opens_.size(), 0.f);
  radOut_.assign(radiators_.size(), 0.f);
  jets_.assign(radiators_.size(), {});
  jetAlpha_ = 1.f - std::exp(-1.f / (0.005f * fs_));
}

// DESIGN §6.2. Runners (valve at end A) into a plenum; the throttle junction
// carries the throttle plate as a series resistance on the throttle-body port
// and is the injection point for throttle hiss; then the duct, the airbox
// (filter: absorption, and the chamber bypass above its cross mode), and the
// snorkel, whose mouth radiates in the engine bay.
std::unique_ptr<Network> Network::buildIntake(const EngineSpec& e, const IntakeSpec& in, float fs,
                                              int oversample, NetworkOptions opt) {
  auto net = std::unique_ptr<Network>(new Network());
  Network& N = *net;
  N.opt_ = opt;
  N.fs_ = fs;
  N.os_ = std::max(1, oversample);
  N.fsInt_ = fs * N.os_;
  const int n = e.cylinders;
  N.valves_.assign(n, {});
  ExhaustSpec unused;
  NetworkBuilder B{N, unused, {}, {}};

  const float plenumLen = std::clamp(0.06f * n, 0.12f, 0.6f);
  const int plenum = N.addPipe(chamberFor(in.plenumVolume, plenumLen), 0.f);
  std::vector<Port> head;
  for (int c = 0; c < n; ++c) {
    const int p = N.addPipe(in.runner, 0.f);
    N.valvePipe_.push_back(p);
    const int node = N.addNode(Kind::Valve, {{p, true}});
    N.nodes_[node].valve = c;
    head.push_back({p, false});
  }
  head.push_back({plenum, true});
  N.addNode(Kind::Junction, head);

  const int body = N.addPipe({0.08f, in.throttleDiameter}, 0.f);
  Port bodyPort{body, true};
  bodyPort.ctl = true;
  const int tnode = N.addNode(Kind::Junction, {{plenum, false}, bodyPort});
  N.nodes_[tnode].inject = int(InjectPoint::Throttle);

  auto p = B.joinTo({{body, false}}, {N.addPipe(in.duct, 0.f)});
  N.nodes_.back().inject = int(InjectPoint::Compressor);  // compressor outlet, if a turbo is fitted
  // airbox: a chamber with the paper element in it (absorbs highs)
  const float boxLen = std::cbrt(in.airboxVolume) * 1.3f;
  p = B.wide(p, chamberFor(in.airboxVolume, boxLen), 0.f, 2.f, 5.f, 1500.f);
  const auto tail = B.joinTo(p, {N.addPipe(in.snorkel, 0.f)});
  const int node = N.addNode(Kind::Open, {tail[0]});
  N.nodes_[node].open = int(N.opens_.size());
  N.opens_.emplace_back(0.5f * in.snorkel.diameter, N.fsInt_, wg::soundSpeed(300.f));
  N.radiators_.push_back(node);
  N.taps_.push_back({0.9f, 0.45f, 0.6f, true});

  finishLosses(N, opt);
  N.finishBuild();
  N.setGasTemperature(320.f, 300.f, true);
  return net;
}

void Network::setGasTemperature(float headerK, float tailK, bool immediate) {
  headerK_ = headerK;
  for (size_t i = 0; i < pipes_.size(); ++i)
    pipes_[i].setTemperature(headerK + (tailK - headerK) * pipeFrac_[i], immediate);
  for (auto& o : opens_) o.setSoundSpeed(wg::soundSpeed(tailK));
  tailK_ = tailK;
}

void Network::step() {
  float Y[kMaxPorts], in[kMaxPorts], out[kMaxPorts];
  for (auto& nd : nodes_) {
    const int np = int(nd.ports.size());
    for (int i = 0; i < np; ++i) {
      const auto& p = pipes_[nd.ports[i].pipe];
      Y[i] = p.Y();
      in[i] = nd.ports[i].endA ? p.outA() : p.outB();
    }
    switch (nd.kind) {
      case Kind::Junction: {
        const float Usrc = nd.inject >= 0 ? injectU_[nd.inject] : 0.f;
        if (!nd.elements) { wg::scatter(Y, in, out, np, Usrc, 0.f); break; }
        // Each pipe end is a Thevenin source (2·in, Z) behind its series
        // elements: resistance R, inertance (companion R_L, e_L), compliance (R_C, e_C).
        float Yp[kMaxPorts], src[kMaxPorts], RL[kMaxPorts], RC[kMaxPorts];
        float num = Usrc, den = 0.f;
        for (int i = 0; i < np; ++i) {
          Port& pt = nd.ports[i];
          const auto& pp = pipes_[pt.pipe];
          const float Zref = pt.ref >= 0 ? 1.f / pipes_[pt.ref].Y() : 0.f;
          RL[i] = pt.lpHz > 0.f ? Zref * fsInt_ / (float(M_PI) * pt.lpHz) : 0.f;
          RC[i] = pt.hpHz > 0.f ? float(M_PI) * pt.hpHz * Zref / fsInt_ : 0.f;
          const float R = (pt.zeta > 0.f ? pt.zeta * pt.uEff / (Y[i] * pp.c()) : 0.f) + (pt.ctl ? ctlR_ : 0.f);
          Yp[i] = 1.f / (1.f / Y[i] + R + RL[i] + RC[i]);
          src[i] = 2.f * in[i] - pt.eL - pt.eC;
          num += Yp[i] * src[i];
          den += Yp[i];
        }
        const float pj = den > 0.f ? num / den : 0.f;
        for (int i = 0; i < np; ++i) {
          Port& pt = nd.ports[i];
          const float U = Yp[i] * (src[i] - pj);  // from the pipe into the node
          out[i] = in[i] - U / Y[i];
          if (RL[i] > 0.f) pt.eL = -(2.f * RL[i] * U + pt.eL);
          if (RC[i] > 0.f) pt.eC = pt.eC + 2.f * RC[i] * U;
          if (pt.zeta > 0.f) pt.uEff += uAlpha_ * (std::fabs(U) / pipes_[pt.pipe].area() - pt.uEff);
        }
        break;
      }
      case Kind::Valve: {
        Valve& v = valves_[nd.valve];
        v.pj = wg::scatter(Y, in, out, 1, v.Yv * v.P + v.Uext, v.Yv);
        v.U = v.Yv * (v.P - v.pj) + v.Uext;
        break;
      }
      case Kind::Closed: out[0] = in[0]; break;
      case Kind::Open: {
        // exit loss: the outflow jet loses its dynamic head, R = ρ·|u|/A (ζ = 1)
        float k = 1.f;
        if (opt_.junctionLoss) {
          const auto& pp = pipes_[nd.ports[0].pipe];
          float& u = openUEff_[nd.open];
          u += uAlpha_ * (std::fabs(opens_[nd.open].mouthFlow()) / pp.area() - u);
          const float RY = u / pp.c();  // R·Y = (ρ·u/A)·(A/(ρ·c))
          k = (1.f - RY) / (1.f + RY);
        }
        out[0] = opens_[nd.open].process(in[0], Y[0], k);
        break;
      }
    }
    for (int i = 0; i < np; ++i) {
      auto& p = pipes_[nd.ports[i].pipe];
      if (nd.ports[i].endA) p.inA(out[i]); else p.inB(out[i]);
    }
  }
  for (auto& p : pipes_) p.tick();
}

void Network::tick() {
  for (auto& r : radOut_) r = 0.f;
  for (int k = 0; k < os_; ++k) {
    step();
    for (size_t i = 0; i < radiators_.size(); ++i)
      radOut_[i] += opens_[nodes_[radiators_[i]].open].radiated();
  }
  const float inv = 1.f / float(os_);
  for (auto& r : radOut_) r *= inv;
  if (meanKgS_ > 0.f && jetGain_ > 0.f) jetNoise();
}

// The turbulent jet leaving each tailpipe (DESIGN §6.1.2): sound power 1e-4·M⁵ of the
// jet's kinetic power ½ρu³A (the throttle hiss's efficiency), so ∝ u⁸, u the mean flow
// plus the pulsation at the mouth; a haystack spectrum peaking at a Strouhal number of 0.2.
void Network::jetNoise() {
  const float rho = wg::gasDensity(tailK_);
  float area = 0.f;
  for (int n : radiators_) area += pipes_[nodes_[n].ports[0].pipe].area();
  const float mean = meanKgS_ / (rho * area);
  const bool retune = (jetCount_++ & 15) == 0;
  for (size_t i = 0; i < jets_.size(); ++i) {
    Jet& j = jets_[i];
    const auto& pp = pipes_[nodes_[radiators_[i]].ports[0].pipe];
    // (no jet noise while the pipe breathes in; no faster than sound)
    const float u = std::clamp(mean + opens_[nodes_[radiators_[i]].open].mouthFlow() / pp.area(), 0.f, pp.c());
    j.u += jetAlpha_ * (u - j.u);
    if (retune) {
      const float d = 2.f * std::sqrt(pp.area() / float(M_PI));
      const float fp = std::clamp(0.2f * j.u / d, 20.f, 0.2f * fs_);
      j.a = std::exp(-2.f * float(M_PI) * fp / fs_);
      j.g = std::sqrt(0.5f * fs_ / (fp * 0.25f * float(M_PI)));  // unit rms after the filters
    }
    jetRng_ = jetRng_ * 1664525u + 1013904223u;
    const float x = float(int32_t(jetRng_)) * (1.732f / 2147483648.f);
    j.hp = j.a * (j.hp + x - j.hx);
    j.hx = x;
    j.lp += (1.f - j.a) * (j.hp - j.lp);
    const float M = u / 343.f, M2 = M * M;
    // W = 1e-4·M⁵·½ρu³A; p at 1 m = sqrt(W·ρ0c0/4π)
    const float prms = M2 * M2 * std::sqrt(1e-4f * 0.5f * rho * 343.f * 343.f * 343.f * pp.area() * 412.f / (4.f * float(M_PI)));
    radOut_[i] += jetGain_ * prms * j.g * j.lp;
  }
}

double Network::energy() const {
  double e = 0;
  for (auto& p : pipes_) e += p.energy();
  // stored in series inertances and compliances (wave-digital form: e²/(4R))
  for (auto& nd : nodes_)
    for (auto& pt : nd.ports) {
      if (pt.ref < 0) continue;
      const float Zref = 1.f / pipes_[pt.ref].Y();
      if (pt.lpHz > 0.f) e += double(pt.eL) * pt.eL / (4.0 * Zref * fsInt_ / (M_PI * pt.lpHz));
      if (pt.hpHz > 0.f) e += double(pt.eC) * pt.eC / (4.0 * M_PI * pt.hpHz * Zref / fsInt_);
    }
  return e;
}

void Network::debugPorts() const {
  for (size_t n = 0; n < nodes_.size(); ++n) {
    const auto& nd = nodes_[n];
    if (nd.kind != Kind::Junction || !nd.elements) continue;
    std::printf("node %zu:", n);
    for (auto& pt : nd.ports) {
      const auto& pp = pipes_[pt.pipe];
      std::printf("  [pipe %d d=%.3f zeta %.2f u %.1f R/Z %.3f]", pt.pipe, 2 * std::sqrt(pp.area() / M_PI), pt.zeta,
                  pt.uEff, pt.zeta * pt.uEff / pp.c());
    }
    std::printf("\n");
  }
  for (size_t i = 0; i < opens_.size(); ++i) std::printf("open %zu: u %.1f RY %.3f\n", i, openUEff_[i], openUEff_[i] / pipes_[nodes_[radiators_[i]].ports[0].pipe].c());
}

int Network::clampedPipes() const {
  return int(std::count_if(pipes_.begin(), pipes_.end(), [](const wg::Pipe& p) { return p.clamped(); }));
}

}  // namespace es
