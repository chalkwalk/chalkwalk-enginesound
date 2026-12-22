#pragma once
#include "es/Network.h"
#include <vector>

namespace es {

// Cabin: at the driver's head (setEar), but with no glass or body in the way yet
enum class ListenerPos { ExteriorRear, EngineBay, Cabin };

// Mixes sources to stereo at a listener position facing forward: gain 1/r, delay
// r/c (whole samples), then a head between the two ears. Each ear hears a source
// sooner or later by its path round the head (Woodworth), and its highs lifted or
// shadowed (Brown & Duda 1998's one-pole-one-zero sphere); lows reach both alike.
// (An amplitude pan put the intake in one ear alone.) An enclosed source
// (engine bay) heard from outside loses 10 dB to the bonnet and undertray and
// is low-passed at 1.2 kHz by the body's shadow; with the bonnet up (EngineBay)
// it is heard directly. Sources are the
// network's open ends followed by any extra point sources (layer outputs).
class Listener {
 public:
  Listener(const Network&, float fs, const std::vector<RadiatorTap>& extra = {});
  void setPosition(ListenerPos);
  // the driver's head, for Cabin: m from the middle of the wheelbase, forward, left and up from the road
  void setEar(float x, float y, float z) { ear_[0] = x; ear_[1] = y; ear_[2] = z; if (pos_ == ListenerPos::Cabin) layout(); }
  int sourceCount() const { return int(taps_.size()); }
  // src: one pressure at 1 m per source, in the order above
  void process(const float* src, float& L, float& R);

 private:
  struct Ear { int delay = 0; float b0 = 1, b1 = 0, x = 0, y = 0; };
  struct Path { float g = 0; Ear ear[2]; float lpA = 0.f, lp[2] = {}; };  // lpA > 0: body shadow low-pass
  float headA1_ = 0, ear_[3] = {-0.40f, 0.36f, 1.10f};
  void layout();
  std::vector<RadiatorTap> taps_;
  std::vector<Path> paths_;
  std::vector<std::vector<float>> lines_;
  unsigned w_ = 0, mask_ = 0;
  float fs_;
  ListenerPos pos_ = ListenerPos::ExteriorRear;
  // 2nd-order Butterworth high-pass at 20 Hz per channel: nobody hears infrasound
  float hb0_, hb1_, hb2_, ha1_, ha2_;
  float hx_[2][2] = {}, hy_[2][2] = {};
  float highpass(int ch, float x);
};

}  // namespace es
