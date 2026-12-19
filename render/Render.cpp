#include "Render.h"
#include "es/Synth.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <sstream>

namespace es::render {

bool parseDrive(const std::string& text, Drive& d, std::string* err) {
  auto j = nlohmann::json::parse(text, nullptr, false);
  if (j.is_discarded() || !j.contains("events")) { if (err) *err = "drive: need {\"events\":[...]}"; return false; }
  d = Drive{};
  for (auto& e : j["events"]) {
    DriveEvent ev;
    ev.t = e.value("t", 0.f); ev.throttle = e.value("throttle", 0.f); ev.brake = e.value("brake", 0.f);
    ev.clutch = e.value("clutch", 1.f); ev.gear = e.value("gear", 0); ev.starter = e.value("starter", false);
    d.events.push_back(ev);
  }
  std::sort(d.events.begin(), d.events.end(), [](auto& a, auto& b) { return a.t < b.t; });
  d.duration = j.value("duration", d.events.empty() ? 5.f : d.events.back().t + 1.f);
  if (j.contains("autoShift")) {
    d.autoShift = true;
    d.autoShiftRpm = j["autoShift"].value("upRpm", 0.f);
    d.shiftTime = j["autoShift"].value("shiftTime", 0.25f);
    d.maxGear = j["autoShift"].value("maxGear", 99);
  }
  return true;
}

bool parseForcedCurve(const std::string& csv, ForcedCurve& c, std::string* err) {
  std::istringstream in(csv);
  std::string line;
  c = ForcedCurve{};
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#' || std::isalpha((unsigned char)line[0])) continue;
    float t, r, l = -1;
    int n = std::sscanf(line.c_str(), "%f,%f,%f", &t, &r, &l);
    if (n < 2) continue;
    c.t.push_back(t); c.rpm.push_back(r);
    if (n == 3) c.load.push_back(l);
  }
  if (c.t.size() < 2) { if (err) *err = "rpm curve: need at least two rows of t,rpm[,load]"; return false; }
  return true;
}

static float interp(const std::vector<float>& t, const std::vector<float>& v, float x) {
  if (x <= t.front()) return v.front();
  if (x >= t.back()) return v.back();
  auto it = std::upper_bound(t.begin(), t.end(), x);
  size_t i = size_t(it - t.begin());
  float a = (x - t[i - 1]) / (t[i] - t[i - 1]);
  return v[i - 1] + a * (v[i] - v[i - 1]);
}

Result run(const CarConfig& cfg, const Drive& drive, const ForcedCurve* forced, const Options& o) {
  const float fs = 48000;
  const int B = 256;
  Synth s(fs, o.oversample);
  s.setMasterGain(o.masterGain);
  s.setListener(ListenerPos(o.listener));
  s.requestConfig(std::make_shared<CarConfig>(cfg));
  s.pollConfig();
  if (o.soloLayer >= 0) { LayerControl lc; lc.solo = true; s.setLayer(o.soloLayer, lc); }
  Result r;
  const float dur = forced ? forced->t.back() : drive.duration;
  const int blocks = int(dur * fs / B);
  r.stereo.reserve(size_t(blocks) * B * 2);
  std::vector<float> L(B), R(B);
  std::ostringstream csv;
  if (o.wantCsv) csv << "t,rpm,load,throttle,gear,speed_ms,fuel_cut,header_k\n";
  int curGear = 0, shiftBlocks = 0;
  double sumLayer[kMaxLayers] = {}, sumNet = 0, sumBlock = 0;
  int nMeters = 0, layerCount = 1;
  float lastRpm = 0;
  int nextCsv = 0;
  auto t0 = std::chrono::steady_clock::now();
  for (int b = 0; b < blocks; ++b) {
    const float t = b * B / fs;
    Controls c;
    if (forced) {
      c.forced = true;
      c.forcedRpm = interp(forced->t, forced->rpm, t);
      c.forcedLoad = forced->load.empty() ? 1.f : interp(forced->t, forced->load, t);
    } else if (!drive.events.empty()) {
      const auto& ev = drive.events;
      size_t i = 0;
      while (i + 1 < ev.size() && ev[i + 1].t <= t) ++i;
      const DriveEvent& a = ev[i];
      const DriveEvent& nb = i + 1 < ev.size() ? ev[i + 1] : a;
      const float f = (nb.t > a.t) ? std::clamp((t - a.t) / (nb.t - a.t), 0.f, 1.f) : 0.f;
      c.throttle = a.throttle + f * (nb.throttle - a.throttle);
      c.brake = a.brake + f * (nb.brake - a.brake);
      c.clutch = a.clutch + f * (nb.clutch - a.clutch);
      c.starter = a.starter;
      if (b == 0 || a.gear != curGear) { if (!(drive.autoShift && a.gear > 0 && curGear > a.gear)) curGear = a.gear; }
      // auto upshift: lift and declutch for shiftTime, then next gear
      const float upRpm = drive.autoShiftRpm > 0 ? drive.autoShiftRpm : 0.92f * cfg.engine.redlineRpm;
      if (drive.autoShift && curGear > 0 && shiftBlocks == 0 && lastRpm > upRpm &&
          curGear < std::min<int>(drive.maxGear, (int)cfg.car.gearRatios.size())) {
        shiftBlocks = int(drive.shiftTime * fs / B);
        ++curGear;
      }
      if (shiftBlocks > 0) { --shiftBlocks; c.throttle = 0; c.clutch = 0; }
      c.gear = curGear;
    }
    s.setControls(c);
    s.process(L.data(), R.data(), B);
    for (int i = 0; i < B; ++i) { r.stereo.push_back(L[i]); r.stereo.push_back(R[i]); }
    Meters m;
    if (s.readMeters(m)) {
      lastRpm = m.state.rpm;
      layerCount = m.layerCount;
      for (int k = 0; k < m.layerCount; ++k) sumLayer[k] += m.layerMicros[k];
      sumNet += m.networkMicros; sumBlock += m.blockMicros; ++nMeters;
      if (o.wantCsv && b * B >= nextCsv) {
        nextCsv += int(0.01f * fs);
        char line[160];
        std::snprintf(line, sizeof line, "%.3f,%.1f,%.3f,%.3f,%d,%.2f,%d,%.0f\n", t, m.state.rpm, m.state.load,
                      m.state.throttle, m.state.gear, m.state.speedMs, int(m.state.fuelCut), m.headerK);
        csv << line;
      }
    }
  }
  r.wallSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  r.audioSeconds = blocks * B / fs;
  r.csv = csv.str();
  if (nMeters) {
    for (int k = 0; k < layerCount; ++k) r.layerMicros.push_back(sumLayer[k] / nMeters);
    r.networkMicros = sumNet / nMeters;
    r.blockMicros = sumBlock / nMeters;
  }
  return r;
}

}  // namespace es::render
