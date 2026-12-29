#pragma once
#include "es/Network.h"
#include <cmath>
#include <vector>

namespace es {

// Cabin: at the driver's head (setEar), in the open or shut in by glass and body (setClosed)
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
  // Cabin only. Closed: every source comes in through the body, quieter and duller, part of it straight to
  // the ears and the rest off the cabin's surfaces (DESIGN §7). Open (a roadster, a single-seater): neither
  void setClosed(bool c) { if (c != closed_) { closed_ = c; layout(); } }
  // Cabin, closed: windows broken out, a bit each: 0 rear, 1 front left, 2 front right, 3 back left, 4 back right. Each lets the outside straight in to an ear with a
  // clear line through it, and the rest of what falls on it into the cabin (DESIGN §7)
  void setOpen(unsigned panes) { if (panes != open_) { open_ = panes; layout(); } }
  static constexpr int kPanes = 5;
  // the share of an outside sound with no one place (rain) that comes in, as a pressure
  float letsIn() const { return closed_ && pos_ == ListenerPos::Cabin ? letsIn_ : 1.f; }
  int sourceCount() const { return int(taps_.size()); }
  // src: one pressure at 1 m per source, in the order above
  // addL, addR: more sound already at the two ears, outside any body (the other cars)
  // everything the car gives out, as one source at 1 m; what comes out from under the bonnet 10 dB down
  float given(const float* src) const { float s = 0.f; for (size_t i = 0; i < taps_.size(); ++i) s += taps_[i].enclosed ? 0.316f * src[i] : src[i]; return s; }
  const float* at() const { return at_; }  // where it listens: m ahead, left and up, as the sources are given
  void process(const float* src, float& L, float& R, float addL = 0.f, float addR = 0.f);

 private:
  struct Ear { int delay = 0; float b0 = 1, b1 = 0, x = 0, y = 0; };
  struct Path { float g = 0; Ear ear[2]; float lpA = 0.f, lp[2] = {}; };  // lpA > 0: body shadow low-pass
  float at_[3] = {-5.f, 0.f, 1.2f};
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
  bool closed_ = false;
  unsigned open_ = 0;
  // through the open windows, for each source and for the sound already at each ear: straight to the ear, and into the room;
  // now and wanted (a window goes in 30 ms: no step)
  std::vector<float> ear1_, ear1To_, room1_, room1To_;
  float side_[2] = {}, sideTo_[2] = {}, sideRoom_[2] = {}, sideRoomTo_[2] = {}, letsIn_ = 0, openK_ = 0;
  bool airy_ = false;  // any of them not nothing
  void windows();
  // the body: a gain and a third-order low-pass, for each ear and for the cabin's reflections
  struct Shell { float x1 = 0, y1 = 0, u1 = 0, u2 = 0, v1 = 0, v2 = 0; };
  Shell shell_[3];
  float s1b_ = 0, s1a_ = 0, s2b_ = 0, s2a1_ = 0, s2a2_ = 0;
  float through(Shell&, float x) const;
  // the reflections: eight paths across the cabin, each feeding all
  static constexpr int kPaths = 8;
  static constexpr unsigned kRoom = 1024;  // samples; over 4.8 m at 48 kHz
  std::vector<float> room_[kPaths];
  int roomLen_[kPaths] = {};
  float roomKeep_[kPaths] = {}, roomGain_ = 1.f, shellGain_ = 1.f, directGain_ = 1.f, sideK_ = 0, midLp_ = 0, sideLp_ = 0;
  unsigned rw_ = 0;
  void reflect(float in, float& mid, float& side);
  void enter(float mono, float& L, float& R, float straightL, float straightR, float in);
};

}  // namespace es
