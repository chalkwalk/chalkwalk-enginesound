#pragma once
#include "es/EngineSpec.h"
#include "es/ExhaustSpec.h"
#include "es/Network.h"

namespace es {

// The gas one cylinder sends into its header in one cycle.
struct ExhaustCharge {
  float fuel = 0;       // unburnt fuel, kg
  float air = 0;        // air still carrying its oxygen, kg
  float inert = 0;      // burned gas, kg
  float T = 300;        // K, the mean of what leaves, as it reaches the port
  float front = 0;      // K, the first of it to leave, the hottest (0: as the mean)
  bool flame = false;   // the burn was still going when the exhaust valve opened
};

struct AfterburnStats {
  int pops = 0;
  double heatJ = 0;       // released in pops
  double catJ = 0;        // oxidised quietly in the catalyst
  double ventedKg = 0;    // fuel that left the tailpipe unburnt
  int byZone[4] = {};     // pops in the header, collector and cat, muffler, tailpipe
};

// Afterfire (DESIGN §6.1.1): each cycle's exhaust charge is a parcel carried down
// the system with the mean flow. Parcels exchange heat with the pipe walls, mix
// with their neighbours where the headers meet, give up fuel in a lit catalyst,
// and ignite where they are flammable and either still burning or hot enough for
// long enough. A parcel that ignites burns at once: a volume source at that point
// of the network whose size comes from the heat it releases.
class Afterburn {
 public:
  static constexpr int kMaxParcels = 256, kMaxPops = 32, kTick = 16, kMaxCyl = 16;
  Afterburn(const EngineSpec&, const ExhaustSpec&, float fs);
  void emit(int cyl, const ExhaustCharge&);
  // one sample: moves the parcels every kTick samples and sounds the pops
  void step(Network&, float gate);
  // the header wall temperature (K); the wall cools along the system
  void setWallK(float headerK) { wallK_ = headerK; catK_ = 0.f; }
  float wallK() const { return wallK_; }
  float gasK() const { return gasK_; }  // mean exhaust gas temperature leaving the valves
  const AfterburnStats& stats() const { return stats_; }

  // Volume a heat release Q (J) adds at pressure p: at constant pressure
  // dV = (γ−1)/γ · Q/p (ideal gas, cp/R = γ/(γ−1)).
  static float popVolume(float heatJ, float p = 101325.f);
  // Flammability limits as equivalence ratios at temperature T (K): gasoline
  // 1.4–7.6 % by volume at 25 °C, about φ 0.7–4, widening with temperature as
  // the modified Burgess–Wheeler law (Zabetakis, USBM Bulletin 627, 1965).
  static float leanLimit(float T);
  static float richLimit(float T);
  // Whether a parcel can carry a flame: its fuel, counted against all its gas, at
  // least the lean limit; no richer than the rich limit against its air; and air
  // at least the limiting oxygen concentration, ~12 % O2 by volume with inert
  // diluent for gasoline (Zabetakis 1965), i.e. 57 % air, easing with temperature
  // as the lean limit does. A trace of mixture in burned gas cannot burn.
  static bool flammable(const ExhaustCharge&);
  // Autoignition delay (s) of a gasoline-air mixture at ~1 atm: Arrhenius with
  // E/R = 20 000 K (~40 kcal/mol), 1 ms at 1200 K, from the shock-tube range
  // for iso-octane near 1 atm (Davidson et al., Proc. Combust. Inst. 29, 2002).
  static float ignitionDelay(float T);

 private:
  struct Parcel {
    ExhaustCharge g;
    float s = 0, ign = 0;
    int cyl = 0;
    bool mixed = false, catDone = false, alive = false;
  };
  struct Pop { int zone = 0, cyl = 0, i = 0, len = 1; float dv = 0; };
  int zoneAt(float s) const;
  float wallAt(float s) const;
  float areaAt(float s, float& d) const;
  void tick(float dt);
  void ignite(Parcel&, int zone);

  float fs_;
  int ncyl_;
  // positions along the system (m): header end, cat start/end, muffler start, tail start, exit
  float sHead_, sCat0_, sCat1_, sMuff_, sTail_, sEnd_;
  bool cat_;
  float aHead_, dHead_, aSec_, dSec_, aCat_, dCat_, aMid_, dMid_, aMuff_, dMuff_, aTail_, dTail_;
  Parcel parcels_[kMaxParcels];
  Pop pops_[kMaxPops];
  int nPops_ = 0, tickCount_ = 0;
  ExhaustCharge plug_;
  bool plugValid_ = false;
  float plugAge_ = 0;
  float massAcc_ = 0, mdot_ = 0;          // kg emitted since the last tick; mean kg/s
  float heatAcc_ = 0, gasK_ = 600.f;      // mass-weighted exit temperature
  float wallK_ = 600.f, sinceFlow_ = 0;
  float catK_ = 0.f, catJperK_ = 600.f;  // the catalyst brick (0: starts at the wall's temperature)
  AfterburnStats stats_;
};

}  // namespace es
