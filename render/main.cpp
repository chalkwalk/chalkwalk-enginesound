// es-render: run a scripted drive through engine_core, write WAV/CSV/CPU report.
#include "DirectFit.h"
#include "Render.h"
#include "es/PresetIO.h"
#include "es/Synth.h"
#include "es/io/Wav.h"
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

static bool slurp(const char* path, std::string& out) {
  std::ifstream f(path);
  if (!f) return false;
  std::stringstream s; s << f.rdbuf(); out = s.str();
  return true;
}

int main(int argc, char** argv) {
  const char *preset = nullptr, *drivePath = nullptr, *out = nullptr, *csvPath = nullptr, *curvePath = nullptr, *direct = nullptr;
  bool cpu = false;
  es::render::Options opt;
  for (int i = 1; i < argc; ++i) {
    auto arg = [&](const char* name) { return !std::strcmp(argv[i], name) && i + 1 < argc; };
    if (arg("--preset")) preset = argv[++i];
    else if (arg("--drive")) drivePath = argv[++i];
    else if (arg("--out")) out = argv[++i];
    else if (arg("--direct")) direct = argv[++i];
    else if (arg("--csv")) csvPath = argv[++i];
    else if (arg("--forced-rpm-curve")) curvePath = argv[++i];
    else if (arg("--gain")) opt.masterGain = float(std::atof(argv[++i]));
    else if (arg("--oversample")) opt.oversample = std::atoi(argv[++i]);
    else if (arg("--listener")) opt.listener = !std::strcmp(argv[++i], "bay") ? 1 : 0;
    else if (arg("--solo")) {
      const char* name = argv[++i];
      for (int k = 0; k < es::kMaxLayers; ++k) if (!std::strcmp(es::Synth::layerName(k), name)) opt.soloLayer = k;
      if (opt.soloLayer < 0) { std::fprintf(stderr, "unknown layer %s\n", name); return 2; }
    } else if (!std::strcmp(argv[i], "--cpu")) cpu = true;
    else {
      std::fprintf(stderr,
                   "usage: es-render --preset P.json (--drive D.json | --forced-rpm-curve C.csv) [--out out.wav]\n"
                   "                 [--csv state.csv] [--cpu] [--solo LAYER] [--gain G] [--oversample N]\n"
                   "                 [--listener rear|bay]\n"
                   "       es-render --preset P.json --direct OUT.esd   (its cheap sound, es/Direct.h; about 15 s)\n");
      return 2;
    }
  }
  if (!preset || (!drivePath && !curvePath && !direct)) { std::fprintf(stderr, "need --preset and --drive or --forced-rpm-curve\n"); return 2; }
  std::string text, err;
  if (!slurp(preset, text)) { std::fprintf(stderr, "cannot read %s\n", preset); return 1; }
  auto cfg = es::parseConfig(text, &err);
  if (!cfg) { std::fprintf(stderr, "%s: %s\n", preset, err.c_str()); return 1; }
  if (direct) {
    es::DirectTable t = es::render::fitDirect(*cfg);
    t.source = es::directSource(text);
    if (!t.save(direct)) { std::fprintf(stderr, "cannot write %s\n", direct); return 1; }
    return 0;
  }
  es::render::Drive drive;
  es::render::ForcedCurve curve;
  if (drivePath) {
    if (!slurp(drivePath, text) || !es::render::parseDrive(text, drive, &err)) { std::fprintf(stderr, "%s: %s\n", drivePath, err.c_str()); return 1; }
  }
  if (curvePath) {
    if (!slurp(curvePath, text) || !es::render::parseForcedCurve(text, curve, &err)) { std::fprintf(stderr, "%s: %s\n", curvePath, err.c_str()); return 1; }
  }
  opt.wantCsv = csvPath != nullptr;
  auto r = es::render::run(*cfg, drive, curvePath ? &curve : nullptr, opt);
  if (out && !es::wav::writeFloat(out, r.stereo.data(), r.stereo.size() / 2, 2, 48000)) {
    std::fprintf(stderr, "cannot write %s\n", out); return 1;
  }
  if (csvPath) { std::ofstream f(csvPath); f << r.csv; }
  if (cpu) {
    std::printf("preset %s: %.1f s audio in %.2f s wall, real-time factor %.2fx\n", cfg->name.c_str(), r.audioSeconds,
                r.wallSeconds, r.audioSeconds / r.wallSeconds);
    std::printf("per 256-sample block (budget %.0f us): total %.1f us, network %.1f us", 256 / 48000.0 * 1e6,
                r.blockMicros, r.networkMicros);
    for (size_t k = 0; k < r.layerMicros.size(); ++k) std::printf(", %s %.1f us", es::Synth::layerName(int(k)), r.layerMicros[k]);
    std::printf("\n");
  }
  return 0;
}
