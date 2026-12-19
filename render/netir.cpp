// es-netir: the exhaust network's own response, without the combustion model.
// All valves pass a steady flow (valve pressure --flow, ramped in over 0.2 s,
// settled by 1 s); then a volume-velocity click enters at one valve. The run is
// repeated without the click and subtracted, so the result is the response at
// that operating point (flow-dependent losses included).
// Writes a 3-channel WAV from the click on: radiated pressure (sum of open
// ends), valve flow, valve-end pressure. Transfer function = FFT(ch0)/FFT(ch1).
#include "es/Network.h"
#include "es/PresetIO.h"
#include "es/io/Wav.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>

int main(int argc, char** argv) {
  const char *preset = nullptr, *out = nullptr;
  float headerK = 800.f, tailK = 500.f, seconds = 2.f, flowP = 0.f;
  int cyl = 0, os = 2;
  es::NetworkOptions opt;
  for (int i = 1; i < argc; ++i) {
    auto arg = [&](const char* n) { return !std::strcmp(argv[i], n) && i + 1 < argc; };
    if (arg("--preset")) preset = argv[++i];
    else if (arg("--out")) out = argv[++i];
    else if (arg("--header-k")) headerK = std::atof(argv[++i]);
    else if (arg("--tail-k")) tailK = std::atof(argv[++i]);
    else if (arg("--seconds")) seconds = std::atof(argv[++i]);
    else if (arg("--cyl")) cyl = std::atoi(argv[++i]);
    else if (arg("--oversample")) os = std::atoi(argv[++i]);
    else if (arg("--flow")) flowP = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--no-junction")) opt.junctionLoss = false;
    else if (!std::strcmp(argv[i], "--no-absorption")) opt.absorption = false;
    else if (!std::strcmp(argv[i], "--no-bypass")) opt.bypass = false;
    else {
      std::fprintf(stderr,
                   "usage: es-netir --preset P.json --out ir.wav [--flow PA] [--header-k 800] [--tail-k 500]\n"
                   "                [--seconds 2] [--cyl 0] [--oversample 2] [--no-junction] [--no-absorption]\n"
                   "                [--no-bypass]\n"
                   "  --flow: steady valve pressure in Pa behind every valve (0 = no mean flow;\n"
                   "          4e4 gives roughly full-load exhaust flow for a 2 L engine)\n");
      return 2;
    }
  }
  if (!preset || !out) { std::fprintf(stderr, "need --preset and --out\n"); return 2; }
  std::ifstream f(preset);
  std::stringstream ss; ss << f.rdbuf();
  std::string err;
  auto cfg = es::parseConfig(ss.str(), &err);
  if (!cfg) { std::fprintf(stderr, "%s: %s\n", preset, err.c_str()); return 1; }
  const int settle = 48000, n = int(seconds * 48000);
  auto run = [&](bool click, std::vector<float>& w) {
    auto net = es::Network::build(cfg->engine, cfg->exhaust, 48000.f, os, opt);
    net->setGasTemperature(headerK, tailK, true);
    // flow through every valve; the click is a pressure spike behind cylinder `cyl`
    const float Yv = (flowP > 0.f ? 0.2f : 1e-3f) * net->headerY(cyl);
    w.assign(size_t(n) * 3, 0.f);
    for (int i = 0; i < settle + n; ++i) {
      const float ramp = i < 9600 ? i / 9600.f : 1.f;
      for (int c = 0; c < cfg->engine.cylinders; ++c)
        net->setValve(c, Yv, flowP * ramp + (click && c == cyl && i == settle ? 1e5f : 0.f));
      net->tick();
      if (i < settle) continue;
      float rad = 0;
      for (int r = 0; r < net->radiatorCount(); ++r) rad += net->radiated(r);
      const size_t k = size_t(i - settle) * 3;
      w[k] = rad; w[k + 1] = net->valveFlow(cyl); w[k + 2] = net->valvePressure(cyl);
    }
  };
  std::vector<float> a, b;
  run(true, a);
  run(false, b);
  for (size_t i = 0; i < a.size(); ++i) a[i] -= b[i];
  if (!es::wav::writeFloat(out, a.data(), size_t(n), 3, 48000)) { std::fprintf(stderr, "cannot write %s\n", out); return 1; }
  return 0;
}
