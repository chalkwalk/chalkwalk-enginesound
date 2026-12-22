#pragma once
#include <vector>

namespace es::wg {

float soundSpeed(float tempK);            // m/s, 20.05·√T
float gasDensity(float tempK);            // kg/m³ at 1 atm, 353/T
float admittance(float area, float tempK);  // Y = A / (ρ c)

// A cylindrical duct as a bidirectional digital waveguide carrying pressure
// waves: fractional delay (3rd-order Lagrange), and a one-pole loss filter
// fitted to wall friction (∝ √f / radius), scaled by lossMul (0 = lossless).
// End A is the upstream end. Per sample: read outA/outB, write inA/inB, tick.
class Pipe {
 public:
  Pipe(float length, float diameter, float fs, int maxDelaySamples, float lossMul = 1.f);
  void setTemperature(float tempK, bool immediate = false);  // glides over 1024 samples
  // Absorption (packing, cat monolith): a first-order high shelf per direction,
  // unity at DC and hfLossDb down well above cornerHz. Its DC group delay is
  // taken out of the line so low modes keep their tuning. Call before
  // setTemperature (or follow it with one). hfLossDb 0 turns it off.
  void setAbsorption(float hfLossDb, float cornerHz);
  // Finite-amplitude propagation (DESIGN §5.6): a crest travels faster than a trough, by
  // (γ+1)/(2γ)·p/p0 of the sound speed, so a strong wave steepens along the pipe and its
  // energy moves into the upper harmonics; where a crest catches what went before it, a
  // shock, the overtaken part is lost. Never adds energy. Off by default: a linear pipe.
  // Allocates; call before setTemperature.
  void setFiniteAmplitude(bool on);
  // Turbulent wall friction (DESIGN §5.5): Δp = f·(L/D)·½ρu|u|, as a loss per pass,
  // exp(−f·L·|u|/(2·D·c)), |u| smoothed over 5 ms. Darcy f; 0 turns it off.
  void setFriction(float darcy) { friction_ = darcy; }
  float outA() const { return outA_; }  // wave arriving at end A (travelling B→A)
  float outB() const { return outB_; }  // wave arriving at end B (travelling A→B)
  void inA(float p) { inA_ = p; }       // wave leaving end A into the pipe
  void inB(float p) { inB_ = p; }
  void tick();
  float Y() const { return Y_; }
  float delaySamples() const { return D_; }
  bool clamped() const { return clamped_; }  // length shorter than 2 samples
  double energy() const;                     // Σ Y·p² over stored waves
  float length() const { return length_; }
  float area() const { return area_; }
  float c() const { return c_; }  // sound speed at the current temperature

 private:
  float read(const std::vector<float>& buf) const;
  // the last sample to arrive: how many samples from now, and its pressure
  struct Front { float at = 2.f, p = 0.f; };
  void send(std::vector<float>& buf, Front& f, float p);
  void computeLoss(float tempK);
  float length_, area_, radius_, fs_, lossMul_;
  float Y_ = 1.f, D_ = 2.f, Dtarget_ = 2.f, dD_ = 0.f;
  int glide_ = 0;
  float g_ = 1.f, a_ = 0.f, lpR_ = 0.f, lpL_ = 0.f;
  float c_ = 343.f;
  bool abs_ = false;
  float sb0_ = 1.f, sb1_ = 0.f, sa1_ = 0.f, sDelay_ = 0.f;  // shelf: y = b0·x + b1·x1 − a1·y1
  float sxR_ = 0.f, syR_ = 0.f, sxL_ = 0.f, syL_ = 0.f;
  std::vector<float> bufR_, bufL_;  // R: A→B, L: B→A
  unsigned mask_, w_ = 0;
  float inA_ = 0, inB_ = 0, outA_ = 0, outB_ = 0;
  bool clamped_ = false, finite_ = false;
  Front frontR_, frontL_;
  float friction_ = 0.f, uAbs_ = 0.f, uAlpha_ = 0.f, turb_ = 1.f;
  unsigned count_ = 0;
};

}  // namespace es::wg
