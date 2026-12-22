#pragma once
#include "es/EngineSpec.h"
#include "es/ExhaustSpec.h"
#include "es/IntakeSpec.h"
#include "es/wg/Junction.h"
#include "es/wg/Pipe.h"
#include <cstdint>
#include <memory>
#include <vector>

namespace es {

// Volume-velocity sources at fixed nodes. Muffler: where the mid pipe enters the
// muffler; Tailpipe: where the muffler's outlet meets the tailpipe(s).
enum class InjectPoint { Collector = 0, Throttle, Turbine, Compressor, Muffler, Tailpipe, Count };

// Loss mechanisms beyond wall friction (DESIGN §5.5); each can be switched
// off for measurement.
struct NetworkOptions {
  bool junctionLoss = true;  // flow-separation loss at area changes and the tailpipe exit
  bool absorption = true;    // cat monolith and muffler packing
  bool bypass = true;        // high frequencies beam through wide chambers
  bool steepening = false;   // strong waves steepen in the pipes (DESIGN §5.6: why it is off)
  bool friction = true;      // turbulent friction at the pipe walls
  bool turbine = false;      // exhaust: a turbine (control resistance) after each collector
};

// Source position in the car frame, m (x forward, y left). `enclosed`: inside the
// engine bay, so heard from outside through the bonnet, undertray and body.
// under: beneath the floor and in the wheel arches (the tyres), which keep more out of a closed cabin
struct RadiatorTap { float x = 0, y = 0, z = 0; bool enclosed = false, under = false; };

// A coupled acoustic network (the exhaust, or the intake): pipes joined at
// junctions, one valve termination per cylinder, open ends that radiate.
// build() allocates and is not real-time; everything else is.
class Network {
 public:
  static std::unique_ptr<Network> build(const EngineSpec&, const ExhaustSpec&, float fs,
                                        int oversample, NetworkOptions = {});
  // The intake tract (DESIGN §6.2): runners (valves at end A), plenum, throttle
  // body behind the control resistance, duct, airbox, snorkel mouth radiating.
  static std::unique_ptr<Network> buildIntake(const EngineSpec&, const IntakeSpec&, float fs,
                                              int oversample, NetworkOptions = {});
  // Extra series resistance on the control ports (throttle plate, turbine), acoustic ohms.
  void setControlResistance(float R) { ctlR_ = R; }
  void setValve(int cyl, float Yv, float Pcyl) { valves_[cyl].Yv = Yv; valves_[cyl].P = Pcyl; }
  // The engine's mean exhaust flow (kg/s, all outlets together) and the level of the jet
  // noise it makes at the tailpipes (DESIGN §6.1.2)
  void setMeanFlow(float kgS, float gain) { meanKgS_ = kgS; jetGain_ = gain; }
  float jetSpeed(int i) const { return jets_[i].u; }  // smoothed outflow speed, m/s
  // Extra volume velocity into the pipe at a valve, in parallel with the source.
  void setValveFlow(int cyl, float U) { valves_[cyl].Uext = U; }
  void inject(InjectPoint p, float U) { injectU_[int(p)] = U; }
  void tick();  // one base-rate sample: runs `oversample` internal steps
  float valveFlow(int cyl) const { return valves_[cyl].U; }
  // the part of valveFlow that came from setValveFlow (not through the valve)
  float valveExtFlow(int cyl) const { return valves_[cyl].Uext; }
  float valvePressure(int cyl) const { return valves_[cyl].pj; }
  float headerY(int cyl) const { return pipes_[valvePipe_[cyl]].Y(); }
  // Pressure the valve end would see if blocked: twice the arriving wave.
  float valveBlockedPressure(int cyl) const { return 2.f * pipes_[valvePipe_[cyl]].outA(); }
  int radiatorCount() const { return int(radiators_.size()); }
  float radiated(int i) const { return radOut_[i]; }
  RadiatorTap tap(int i) const { return taps_[i]; }
  void setGasTemperature(float headerK, float tailK, bool immediate = false);
  float headerK() const { return headerK_; }  // the gas temperature at the headers
  double energy() const;
  int oversample() const { return os_; }
  int pipeCount() const { return int(pipes_.size()); }
  int clampedPipes() const;
  void debugPorts() const;  // prints series elements per junction (diagnostics)

 private:
  // A pipe end at a node, optionally behind series elements:
  //  zeta: flow-separation loss, R = ζ·ρ·|u|/A with |u| the smoothed flow speed
  //  lpHz: series inertance (blocks highs), hpHz: series compliance (blocks lows);
  //        corners referenced to the impedance of pipe `ref`.
  struct Port {
    int pipe; bool endA;
    float zeta = 0.f, lpHz = 0.f, hpHz = 0.f;
    int ref = -1;
    bool ctl = false;  // adds the control resistance
    float uEff = 0.f, eL = 0.f, eC = 0.f;
  };
  enum class Kind { Junction, Closed, Open, Valve };
  struct Node {
    Kind kind;
    std::vector<Port> ports;
    int valve = -1, open = -1;
    int inject = -1;
    bool elements = false;  // any port has series elements
  };
  struct Valve { float Yv = 0, P = 0, U = 0, pj = 0, Uext = 0; };

  int addPipe(const PipeSpec&, float pathFrac, float lossMul = 1.f);
  int addNode(Kind, std::vector<Port>);
  void step();
  static void finishLosses(Network&, const NetworkOptions&);
  void finishBuild();

  float fs_ = 48000, fsInt_ = 96000;
  int os_ = 2;
  std::vector<wg::Pipe> pipes_;
  std::vector<float> pipeFrac_;
  std::vector<Node> nodes_;
  std::vector<Valve> valves_;
  std::vector<int> valvePipe_;
  std::vector<wg::OpenEnd> opens_;
  std::vector<int> radiators_;  // node index per open end
  std::vector<float> radOut_;
  std::vector<RadiatorTap> taps_;
  float injectU_[int(InjectPoint::Count)] = {};
  float headerK_ = 800.f, tailK_ = 400.f;
  float uAlpha_ = 0.f;  // smoothing of |u| for junction losses
  float ctlR_ = 0.f;
  std::vector<float> openUEff_;
  struct Jet { float u = 0, hp = 0, hx = 0, lp = 0, a = 0, g = 0; };
  std::vector<Jet> jets_;
  float meanKgS_ = 0.f, jetGain_ = 0.f, jetAlpha_ = 0.f;
  uint32_t jetRng_ = 1, jetCount_ = 0;
  void jetNoise();
  NetworkOptions opt_;

  friend struct NetworkBuilder;
};

}  // namespace es
