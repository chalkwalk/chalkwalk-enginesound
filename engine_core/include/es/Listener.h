#pragma once
#include "es/Network.h"
#include <vector>

namespace es {

enum class ListenerPos { ExteriorRear, EngineBay };

// Mixes sources to stereo at a listener position: gain 1/r, delay r/c (whole
// samples), constant-power pan from the lateral offset. An enclosed source
// (engine bay) heard from outside loses 10 dB to the bonnet and undertray and
// is low-passed at 1.2 kHz by the body's shadow; with the bonnet up (EngineBay)
// it is heard directly. Sources are the
// network's open ends followed by any extra point sources (layer outputs).
class Listener {
 public:
  Listener(const Network&, float fs, const std::vector<RadiatorTap>& extra = {});
  void setPosition(ListenerPos);
  int sourceCount() const { return int(taps_.size()); }
  // src: one pressure at 1 m per source, in the order above
  void process(const float* src, float& L, float& R);

 private:
  struct Path { int delay; float gL, gR, lpA = 0.f, lp = 0.f; };  // lpA > 0: body shadow low-pass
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
