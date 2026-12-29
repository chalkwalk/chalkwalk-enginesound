// The smallest use of the full model: a preset, two seconds idling, then four from 1000 to 6000 rpm under load, to a WAV.
//   one_engine presets/i6.json out.wav
#include "es/PresetIO.h"
#include "es/Synth.h"
#include "es/io/Wav.h"
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>

int main(int argc, char** argv) {
  if (argc < 3) { std::fprintf(stderr, "usage: one_engine PRESET.json OUT.wav\n"); return 2; }
  std::stringstream text;
  text << std::ifstream(argv[1]).rdbuf();
  std::string error;
  auto config = es::parseConfig(text.str(), &error);
  if (!config) { std::fprintf(stderr, "%s: %s\n", argv[1], error.c_str()); return 1; }

  constexpr int rate = 48000, block = 480;  // (samples a second; at a time)
  es::Synth synth{float(rate)};
  synth.requestConfig(std::make_shared<es::CarConfig>(*config));
  synth.pollConfig();  // builds it; in a program with a sound thread, call this from any other

  std::vector<float> out;
  float L[block], R[block];
  for (int i = 0; i < 6 * rate / block; ++i) {
    const float t = float(i * block) / float(rate);
    es::Controls c;
    if (t > 2.f) {  // (else it idles in neutral; or give it throttle, gear and clutch, and its own simple car runs)
      c.forced = true;
      c.forcedRpm = 1000.f + 1250.f * (t - 2.f);
      c.forcedLoad = 0.9f;
    }
    synth.setControls(c);
    synth.process(L, R, block);  // the sound thread's: it neither allocates nor waits
    for (int k = 0; k < block; ++k) { out.push_back(L[k]); out.push_back(R[k]); }
  }
  es::Meters m;
  synth.readMeters(m);
  float peak = 0;
  for (float x : out) peak = std::max(peak, std::abs(x));
  std::printf("%.0f rpm at the end, peak %.2f\n", m.state.rpm, peak);
  if (!es::wav::writeFloat(argv[2], out.data(), out.size() / 2, 2, rate)) { std::fprintf(stderr, "cannot write %s\n", argv[2]); return 1; }
  return peak > 0.01f && m.state.rpm > 5000.f ? 0 : 1;
}
