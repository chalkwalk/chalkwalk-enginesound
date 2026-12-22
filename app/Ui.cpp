#include "App.h"
#include "Audio.h"
#include "es/PresetIO.h"
#include "es/io/Wav.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;
using namespace es;

namespace {
void setStatus(App& a, const std::string& s, double now) { a.status = s; a.statusTime = now; }

void scanPresets(App& a) {
  a.presetNames.clear();
  a.presetPaths.clear();
  std::error_code ec;
  std::vector<fs::path> files;
  for (auto& e : fs::directory_iterator(platformPresetDir(), ec))
    if (e.path().extension() == ".json") files.push_back(e.path());
  std::sort(files.begin(), files.end());
  for (auto& p : files) { a.presetNames.push_back(p.stem().string()); a.presetPaths.push_back(p.string()); }
}

std::string slurp(const std::string& p) { std::ifstream f(p); std::stringstream s; s << f.rdbuf(); return s.str(); }

// Validate by round trip through the preset parser (same rules as files).
bool sendConfig(App& a) {
  std::string err;
  auto c = parseConfig(serializeConfig(a.cfg), &err);
  if (!c) { a.cfgError = err; return false; }
  a.cfgError.clear();
  a.audio.synth.requestConfig(std::make_shared<CarConfig>(*c));
  return true;
}

void loadPreset(App& a, int i) {
  if (i < 0 || i >= (int)a.presetPaths.size()) return;
  std::string err;
  auto c = parseConfig(slurp(a.presetPaths[i]), &err);
  if (!c) { a.cfgError = a.presetNames[i] + ": " + err; return; }
  a.cfg = *c;
  a.presetIdx = i;
  std::snprintf(a.saveName, sizeof a.saveName, "%s", a.presetNames[i].c_str());
  sendConfig(a);
}

float boreAxis(const EngineSpec& e, int c) { return boreAxisDeg(e, c); }

// Pins for even firing in the current firing order: pin = axis − interval·position.
void evenFirePins(EngineSpec& e) {
  const float interval = 720.f / e.cylinders;
  for (int i = 0; i < e.cylinders; ++i) {
    const int c = e.firingOrder[i] - 1;
    if (c < 0 || c >= e.cylinders) return;
    float p = std::fmod(boreAxis(e, c) - interval * i, 360.f);
    if (p < 0) p += 360.f;
    e.crankPinDeg[c] = std::round(p * 10.f) / 10.f;
  }
}

void resizeCylinders(CarConfig& c, int n) {
  auto& e = c.engine;
  n = std::clamp(n, 1, 16);
  e.cylinders = n;
  e.crankPinDeg.resize(n, 0.f);
  e.bank.resize(n, 0);
  e.firingOrder.resize(n);
  for (int i = 0; i < n; ++i) e.firingOrder[i] = i + 1;
  PipeSpec h = c.exhaust.headers.empty() ? PipeSpec{0.5f, 0.04f} : c.exhaust.headers.back();
  c.exhaust.headers.resize(n, h);
  if (e.layout == Layout::V || e.layout == Layout::Flat)
    for (int i = 0; i < n; ++i) e.bank[i] = i % 2;
  evenFirePins(e);
}

float interp(const std::vector<float>& t, const std::vector<float>& v, float x) {
  if (t.empty()) return 0;
  if (x <= t.front()) return v.front();
  if (x >= t.back()) return v.back();
  size_t i = size_t(std::upper_bound(t.begin(), t.end(), x) - t.begin());
  float f = (x - t[i - 1]) / (t[i] - t[i - 1]);
  return v[i - 1] + f * (v[i] - v[i - 1]);
}

// Engine-order lines over a spectrogram image: half orders k/2, k = 1..16.
void drawOrders(ImDrawList* dl, ImVec2 p0, ImVec2 size, int cols, int cylinders,
                const std::function<float(int)>& rpmOfX) {
  if (cylinders <= 0) return;
  for (int k = 1; k <= 16; ++k) {
    const bool firing = (k == cylinders);
    const ImU32 col = firing ? IM_COL32(120, 255, 200, 200) : (k % 2 == 0 ? IM_COL32(200, 200, 255, 70) : IM_COL32(200, 200, 255, 35));
    ImVec2 prev;
    bool have = false;
    const int step = std::max(1, cols / 300);
    for (int x = 0; x < cols; x += step) {
      const float rpm = rpmOfX(x);
      if (rpm < 100.f) { have = false; continue; }
      const float f = k * rpm / 120.f;
      if (f < Spectrogram::kFMin || f > Spectrogram::kFMax) { have = false; continue; }
      ImVec2 p(p0.x + size.x * x / cols, p0.y + size.y * Spectrogram::rowOf(f) / Spectrogram::kRows);
      if (have) dl->AddLine(prev, p, col, firing ? 2.f : 1.f);
      prev = p;
      have = true;
    }
  }
}

void readRpmCsv(const std::string& text, App::Ref& r) {
  std::istringstream in(text);
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || std::isalpha((unsigned char)line[0]) || line[0] == '#') continue;
    float t, rpm, load = -1;
    int n = std::sscanf(line.c_str(), "%f,%f,%f", &t, &rpm, &load);
    if (n >= 2) { r.t.push_back(t); r.rpm.push_back(rpm); if (n == 3) r.load.push_back(load); }
  }
  if (r.load.size() != r.t.size()) r.load.clear();
}
}  // namespace

void appLoadReference(App& a, const std::string& name, const std::vector<unsigned char>& bytes,
                      const std::string& rpmCsv) {
  std::string err;
  auto w = wav::readMemory(bytes.data(), bytes.size(), &err);
  if (!w) { setStatus(a, name + ": " + err, SDL_GetTicks() / 1000.0); return; }
  a.audio.refPlay = false;
  a.refStore.push_back(std::make_unique<std::vector<float>>(std::move(w->samples)));
  App::Ref r;
  r.name = name;
  r.audio = a.refStore.back().get();
  r.seconds = r.audio->size() / 48000.f;
  const int cols = std::clamp(int(r.seconds / 0.0213f), 64, 4096);
  r.spec = std::make_unique<Spectrogram>(cols, 1024);
  r.spec->renderWhole(*r.audio);
  if (!rpmCsv.empty()) readRpmCsv(rpmCsv, r);
  a.ref = std::move(r);
  a.audio.ref.store(a.ref.audio);
  a.audio.refPos = 0;
  setStatus(a, "loaded reference " + name + (a.ref.t.empty() ? " (no rpm curve)" : " with rpm curve"),
            SDL_GetTicks() / 1000.0);
}

void appInit(App& a) {
  scanPresets(a);
  int idx = 0;
  for (size_t i = 0; i < a.presetNames.size(); ++i) if (a.presetNames[i] == "i4_na") idx = int(i);
  if (!a.presetPaths.empty()) loadPreset(a, idx);
  else sendConfig(a);
  a.audio.synth.pollConfig();
  a.audio.synth.setMasterGain(a.masterGain);
}

void appStartAudio(App& a) {
  const char* err = nullptr;
  a.audioRunning = audioStart(a.audio, &err);
  if (!a.audioRunning) a.audioError = err ? err : "audio failed to start";
}

void appEvent(App& a, const SDL_Event& ev) {
  if (ev.type == SDL_EVENT_GAMEPAD_ADDED && !a.pad) a.pad = SDL_OpenGamepad(ev.gdevice.which);
  if (ev.type == SDL_EVENT_GAMEPAD_REMOVED && a.pad) { SDL_CloseGamepad(a.pad); a.pad = nullptr; }
  auto shift = [&](int g) {
    g = std::clamp(g, 0, (int)a.cfg.car.gearRatios.size());
    if (a.autoClutch) { a.pendingGear = g; a.shiftTimer = 0.3f; }
    else a.gear = g;
  };
  if (ev.type == SDL_EVENT_KEY_DOWN && !ev.key.repeat && !ImGui::GetIO().WantTextInput) {
    switch (ev.key.key) {
      case SDLK_A: shift((a.pendingGear >= 0 ? a.pendingGear : a.gear) + 1); break;
      case SDLK_Z: shift((a.pendingGear >= 0 ? a.pendingGear : a.gear) - 1); break;
      case SDLK_N: shift(0); break;
      case SDLK_L: a.listener ^= 1; a.audio.synth.setListener(ListenerPos(a.listener)); break;
      default: break;
    }
  }
  if (ev.type == SDL_EVENT_GAMEPAD_BUTTON_DOWN) {
    if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER) shift(a.gear + 1);
    if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_LEFT_SHOULDER) shift(a.gear - 1);
  }
#ifndef __EMSCRIPTEN__
  if (ev.type == SDL_EVENT_DROP_FILE && ev.drop.data) {
    std::string path = ev.drop.data;
    std::ifstream f(path, std::ios::binary);
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    fs::path side = fs::path(path).replace_extension(".rpm.csv");
    std::string csv = fs::exists(side) ? slurp(side.string()) : std::string();
    appLoadReference(a, fs::path(path).filename().string(), bytes, csv);
  }
#endif
}

static void driveControls(App& a, float dt) {
  const bool* keys = SDL_GetKeyboardState(nullptr);
  const bool typing = ImGui::GetIO().WantTextInput;
  auto ramp = [&](float& v, bool on, float up, float down) { v = std::clamp(v + (on ? up : -down) * dt, 0.f, 1.f); };
  ramp(a.throttle, !typing && keys[SDL_SCANCODE_UP], 2.f, 4.f);
  ramp(a.brake, !typing && keys[SDL_SCANCODE_DOWN], 3.f, 5.f);
  bool clutchIn = !typing && keys[SDL_SCANCODE_SPACE];
  float padThrottle = 0, padBrake = 0;
  if (a.pad) {
    padThrottle = SDL_GetGamepadAxis(a.pad, SDL_GAMEPAD_AXIS_RIGHT_TRIGGER) / 32767.f;
    padBrake = SDL_GetGamepadAxis(a.pad, SDL_GAMEPAD_AXIS_LEFT_TRIGGER) / 32767.f;
    clutchIn = clutchIn || SDL_GetGamepadButton(a.pad, SDL_GAMEPAD_BUTTON_SOUTH);
  }
  a.clutchPedal = std::clamp(a.clutchPedal + (clutchIn ? -10.f : 4.f) * dt, 0.f, 1.f);

  Controls c;
  c.throttle = std::max(a.throttle, padThrottle);
  c.brake = std::max(a.brake, padBrake);
  c.clutch = a.clutchPedal;
  c.starter = !typing && keys[SDL_SCANCODE_S];
  if (a.shiftTimer > 0) {  // auto-clutch shift: lift, declutch, change gear halfway
    a.shiftTimer -= dt;
    c.throttle = 0;
    c.clutch = 0;
    if (a.shiftTimer < 0.15f && a.pendingGear >= 0) { a.gear = a.pendingGear; a.pendingGear = -1; }
    if (a.shiftTimer <= 0) a.shiftTimer = 0;
  }
  c.gear = a.gear;
  if (a.followRef && a.ref.audio && !a.ref.t.empty() && a.audio.refPlay) {
    const float t = a.audio.refPos.load() / 48000.f;
    c.forced = true;
    c.forcedRpm = interp(a.ref.t, a.ref.rpm, t);
    c.forcedLoad = a.ref.load.empty() ? a.refLoad : interp(a.ref.t, a.ref.load, t);
  } else if (a.forcedManual) {
    c.forced = true;
    c.forcedRpm = a.forcedRpm;
    c.forcedLoad = a.forcedLoad;
  }
  a.audio.synth.setControls(c);
}

static void panelDrive(App& a, double now) {
  const auto& s = a.meters.state;
  ImGui::SeparatorText("Drive");
  ImGui::Text("%5.0f rpm", s.rpm);
  ImGui::SameLine(120);
  ImGui::Text("gear %s", a.gear == 0 ? "N" : std::to_string(a.gear).c_str());
  ImGui::SameLine(200);
  ImGui::Text("%3.0f km/h", s.speedMs * 3.6f);
  ImGui::ProgressBar(s.rpm / std::max(1.f, a.cfg.engine.redlineRpm), ImVec2(-1, 6), "");
  ImGui::Text("throttle"); ImGui::SameLine(80); ImGui::ProgressBar(s.throttle, ImVec2(-1, 0));
  ImGui::Text("brake"); ImGui::SameLine(80); ImGui::ProgressBar(a.brake, ImVec2(-1, 0));
  ImGui::Text("clutch"); ImGui::SameLine(80); ImGui::ProgressBar(a.clutchPedal, ImVec2(-1, 0), a.clutchPedal > 0.5f ? "engaged" : "in");
  ImGui::Text("load %.2f  %s%s  exhaust %.0f K", s.load, s.running ? "running" : "STALLED",
              s.fuelCut ? "  fuel cut" : "", a.meters.headerK);
  if (a.cfg.turbo.fitted)
    ImGui::Text("turbo %3.0fk rpm  boost %+.2f bar%s%s", s.turboRpm / 1000.f, s.boostPa / 1e5f,
                s.turbo.wastegate > 0.05f ? "  wastegate" : "", s.turbo.bovKgS > 0.f ? "  blow-off" : "");
  if (!s.running) ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1), "hold S to start");
  ImGui::Checkbox("auto-clutch on shift", &a.autoClutch);
  ImGui::Checkbox("forced rpm/load", &a.forcedManual);
  if (a.forcedManual) {
    ImGui::SliderFloat("rpm", &a.forcedRpm, 500, a.cfg.engine.redlineRpm);
    ImGui::SliderFloat("load", &a.forcedLoad, 0, 1);
  }
  ImGui::TextDisabled("Up throttle  Down brake  Space clutch\nA/Z shift  N neutral  S start  L listener\nDrop a WAV for a reference");

  ImGui::SeparatorText("Car");
  if (ImGui::BeginCombo("preset", a.presetNames.empty() ? "-" : a.presetNames[a.presetIdx].c_str())) {
    for (int i = 0; i < (int)a.presetNames.size(); ++i)
      if (ImGui::Selectable(a.presetNames[i].c_str(), i == a.presetIdx)) loadPreset(a, i);
    ImGui::EndCombo();
  }
  if (ImGui::SliderFloat("volume", &a.masterGain, 0.02f, 3.f, "%.2f", ImGuiSliderFlags_Logarithmic))
    a.audio.synth.setMasterGain(a.masterGain);
  int lp = a.listener;
  ImGui::RadioButton("behind the car", &lp, 0); ImGui::SameLine(); ImGui::RadioButton("engine bay", &lp, 1);
  if (lp != a.listener) { a.listener = lp; a.audio.synth.setListener(ListenerPos(lp)); }

  ImGui::SeparatorText("Layers");
  const double budget = 256.0 / 48000.0 * 1e6;
  for (int i = 0; i < a.audio.synth.layerCount(); ++i) {
    ImGui::PushID(i);
    LayerControl& l = a.layers[i];
    bool ch = ImGui::Checkbox("mute", &l.muted);
    ImGui::SameLine(); ch |= ImGui::Checkbox("solo", &l.solo);
    ImGui::SameLine(); ImGui::Text("%s  %.0f us", Synth::layerName(i), a.meters.layerMicros[i]);
    if (ch) a.audio.synth.setLayer(i, l);
    ImGui::PopID();
  }
  ImGui::Text("network %.0f us   block %.0f us", a.meters.networkMicros, a.meters.blockMicros);
  ImGui::Text("DSP load %.0f%%  late callbacks %d", 100.f * a.audio.dspLoad.load(), a.audio.lateCallbacks.load());
  (void)budget;
  if (a.meters.clampedPipes) ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1), "%d pipe(s) shorter than the delay minimum", a.meters.clampedPipes);

  ImGui::SeparatorText("Record");
  if (!a.recording) {
    if (ImGui::Button("record")) { a.recBuf.clear(); a.recording = true; a.audio.recording = true; }
  } else {
    if (ImGui::Button("stop")) {
      a.audio.recording = false;
      a.recording = false;
      std::vector<float> tmp(1 << 16);
      while (size_t n = a.audio.rec.pop(tmp.data(), tmp.size())) a.recBuf.insert(a.recBuf.end(), tmp.begin(), tmp.begin() + n);
      char name[128];
      std::snprintf(name, sizeof name, "%s_%lld.wav", a.saveName, (long long)SDL_GetTicks());
      std::string where;
      platformSaveWav(name, a.recBuf, &where);
      setStatus(a, "recorded " + where, now);
    }
    ImGui::SameLine();
    ImGui::Text("%.1f s", a.recBuf.size() / 2 / 48000.f);
  }
  if (now - a.statusTime < 6) ImGui::TextWrapped("%s", a.status.c_str());
}

static void panelAnalysis(App& a) {
  ImGui::SeparatorText("Analysis");
  ImGui::Checkbox("order lines", &a.showOrders);
  ImGui::SameLine();
  ImGui::SetNextItemWidth(120);
  ImGui::SliderFloat("floor dB", &a.live.floorDb, -140, -40);
  ImGui::SameLine();
  ImGui::TextDisabled("green = firing order (%d/2), faint = half orders; 20 Hz-16 kHz log", a.cfg.engine.cylinders);
  const float h = a.ref.audio ? ImGui::GetContentRegionAvail().y * 0.5f - 40 : ImGui::GetContentRegionAvail().y - 10;
  const ImVec2 size(ImGui::GetContentRegionAvail().x, std::max(100.f, h));
  const ImVec2 p0 = ImGui::GetCursorScreenPos();
  const float u0 = float(a.live.head()) / a.live.columns();
  ImGui::Image((ImTextureID)(intptr_t)a.live.texture(), size, ImVec2(u0, 0), ImVec2(u0 + 1, 1));
  auto* dl = ImGui::GetWindowDrawList();
  if (a.showOrders) {
    const int cols = a.live.columns(), head = a.live.head();
    drawOrders(dl, p0, size, cols, a.cfg.engine.cylinders, [&](int x) { return a.live.rpmAt((head + x) % cols); });
  }
  for (float f : {50.f, 100.f, 200.f, 500.f, 1000.f, 2000.f, 5000.f, 10000.f}) {
    const float y = p0.y + size.y * Spectrogram::rowOf(f) / Spectrogram::kRows;
    char t[16]; std::snprintf(t, sizeof t, f >= 1000 ? "%.0fk" : "%.0f", f >= 1000 ? f / 1000 : f);
    dl->AddText(ImVec2(p0.x + 3, y - 7), IM_COL32(255, 255, 255, 120), t);
  }

  if (a.ref.audio) {
    ImGui::SeparatorText(("Reference: " + a.ref.name).c_str());
    const bool playing = a.audio.refPlay.load();
    if (ImGui::Button(playing ? "B: back to model" : "A/B: play reference")) {
      if (!playing && a.audio.refPos.load() >= a.ref.audio->size()) a.audio.refPos = 0;
      a.audio.refPlay = !playing;
    }
    ImGui::SameLine();
    if (ImGui::Button("rewind")) a.audio.refPos = 0;
    ImGui::SameLine();
    ImGui::BeginDisabled(a.ref.t.empty());
    ImGui::Checkbox("model follows its rpm", &a.followRef);
    ImGui::EndDisabled();
    if (a.ref.t.empty()) { ImGui::SameLine(); ImGui::TextDisabled("(no .rpm.csv)"); }
    else if (a.ref.load.empty()) { ImGui::SameLine(); ImGui::SetNextItemWidth(100); ImGui::SliderFloat("load", &a.refLoad, 0, 1); }
    const ImVec2 s2(ImGui::GetContentRegionAvail().x, std::max(80.f, ImGui::GetContentRegionAvail().y - 6));
    const ImVec2 q0 = ImGui::GetCursorScreenPos();
    ImGui::Image((ImTextureID)(intptr_t)a.ref.spec->texture(), s2);
    const float x = q0.x + s2.x * (a.audio.refPos.load() / 48000.f) / std::max(0.01f, a.ref.seconds);
    dl->AddLine(ImVec2(x, q0.y), ImVec2(x, q0.y + s2.y), IM_COL32(255, 255, 255, 180), 1.5f);
    if (a.showOrders && !a.ref.t.empty()) {
      const int cols = a.ref.spec->columns();
      drawOrders(dl, q0, s2, cols, a.cfg.engine.cylinders,
                 [&](int c) { return interp(a.ref.t, a.ref.rpm, float(c) / cols * a.ref.seconds); });
    }
    if (ImGui::IsItemClicked()) {
      const float f = (ImGui::GetMousePos().x - q0.x) / s2.x;
      a.audio.refPos = size_t(std::clamp(f, 0.f, 1.f) * a.ref.audio->size());
    }
  }
}

static bool pipeEdit(const char* label, PipeSpec& p) {
  ImGui::PushID(label);
  bool ch = false;
  ImGui::Text("%s", label);
  ImGui::SetNextItemWidth(110); ch |= ImGui::DragFloat("len m", &p.length, 0.005f, 0.02f, 5.f, "%.3f");
  ImGui::SameLine(); ImGui::SetNextItemWidth(110); ch |= ImGui::DragFloat("dia m", &p.diameter, 0.0005f, 0.01f, 0.4f, "%.4f");
  ImGui::PopID();
  return ch;
}

static void panelEditors(App& a, double now) {
  bool ch = false;
  auto& e = a.cfg.engine;
  auto& x = a.cfg.exhaust;
  if (ImGui::BeginTabBar("edit")) {
    if (ImGui::BeginTabItem("Engine")) {
      const char* layouts[] = {"inline", "V", "flat", "single"};
      int lay = int(e.layout);
      if (ImGui::Combo("layout", &lay, layouts, 4)) { e.layout = Layout(lay); resizeCylinders(a.cfg, e.cylinders); ch = true; }
      int n = e.cylinders;
      if (ImGui::InputInt("cylinders", &n)) { resizeCylinders(a.cfg, n); ch = true; }
      if (e.layout == Layout::V) ch |= ImGui::DragFloat("bank angle", &e.bankAngleDeg, 0.5f, 10, 180, "%.1f deg");
      ch |= ImGui::DragFloat("bore", &e.bore, 0.0005f, 0.04f, 0.15f, "%.4f m");
      ch |= ImGui::DragFloat("stroke", &e.stroke, 0.0005f, 0.04f, 0.15f, "%.4f m");
      ch |= ImGui::DragFloat("con rod", &e.conRod, 0.0005f, 0.08f, 0.25f, "%.4f m");
      ch |= ImGui::DragFloat("compression", &e.compressionRatio, 0.05f, 6, 15, "%.1f:1");
      ImGui::Text("displacement %.2f L", displacement(e) * 1000.f);
      ch |= ImGui::DragFloat("redline", &e.redlineRpm, 10, 2000, 12000, "%.0f rpm");
      ch |= ImGui::DragFloat("idle", &e.idleRpm, 5, 400, 2000, "%.0f rpm");
      ch |= ImGui::DragFloat("inertia", &e.inertia, 0.002f, 0.02f, 1.f, "%.3f kg m2");
      ch |= ImGui::DragFloat("EVO", &e.valves.evoDeg, 0.5f, 90, 180, "%.0f deg ATDC");
      ch |= ImGui::DragFloat("EVC", &e.valves.evcDeg, 0.5f, 330, 420, "%.0f deg ATDC");
      ImGui::SeparatorText("Crank and firing");
      if (ImGui::Button("even-fire pins for this order")) { evenFirePins(e); ch = true; }
      for (int i = 0; i < e.cylinders; ++i) {
        ImGui::PushID(i);
        ImGui::Text("cyl %d", i + 1); ImGui::SameLine(60);
        ImGui::SetNextItemWidth(90); ch |= ImGui::DragFloat("pin", &e.crankPinDeg[i], 0.5f, 0, 360, "%.1f");
        if (e.layout == Layout::V || e.layout == Layout::Flat) {
          ImGui::SameLine(); ImGui::SetNextItemWidth(60); ch |= ImGui::SliderInt("bank", &e.bank[i], 0, 1);
        }
        ImGui::PopID();
      }
      ImGui::Text("firing order");
      for (int i = 0; i < e.cylinders; ++i) {
        ImGui::PushID(100 + i);
        if (i) ImGui::SameLine();
        ImGui::SetNextItemWidth(26);
        ch |= ImGui::DragInt("##o", &e.firingOrder[i], 0.1f, 1, e.cylinders);
        ImGui::PopID();
      }
      auto fa = firingAngles(e);
      if (!fa.empty()) {
        std::string s = "fires at:";
        for (int i = 0; i < e.cylinders; ++i) { char b[24]; std::snprintf(b, sizeof b, " %d@%.0f", e.firingOrder[i], fa[e.firingOrder[i] - 1]); s += b; }
        ImGui::TextWrapped("%s", s.c_str());
      }
      ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Exhaust")) {
      const char* coll[] = {"all into one", "4-2-1 pairs", "per bank"};
      const char* cross[] = {"none", "H-pipe", "X-pipe"};
      const char* muff[] = {"straight-through", "chambered", "turbo-style", "none"};
      int cv = int(x.collector), xv = int(x.crossover), mv = int(x.muffler);
      if (ImGui::Combo("collector", &cv, coll, 3)) { x.collector = Collector(cv); ch = true; }
      if (ImGui::Combo("crossover", &xv, cross, 3)) { x.crossover = Crossover(xv); ch = true; }
      if (ImGui::SliderInt("outlets", &x.outlets, 1, 2)) ch = true;
      if (ImGui::Button("all headers equal to cyl 1")) { for (auto& h : x.headers) h = x.headers[0]; ch = true; }
      for (int i = 0; i < (int)x.headers.size(); ++i) {
        char lbl[32]; std::snprintf(lbl, sizeof lbl, "header %d", i + 1);
        ch |= pipeEdit(lbl, x.headers[i]);
      }
      ch |= pipeEdit("secondary / collector out", x.secondary);
      if (x.crossover == Crossover::HPipe) ch |= pipeEdit("H-pipe", x.crossPipe);
      ch |= ImGui::Checkbox("catalytic converter", &x.cat);
      if (x.cat) ch |= pipeEdit("cat body", x.catBody);
      ch |= pipeEdit("mid pipe", x.midPipe);
      ch |= ImGui::Checkbox("resonator", &x.resonator);
      if (ImGui::Combo("muffler", &mv, muff, 4)) { x.muffler = Muffler(mv); ch = true; }
      ch |= ImGui::DragFloat("muffler volume", &x.mufflerVolume, 0.0005f, 0.002f, 0.08f, "%.4f m3");
      ch |= ImGui::DragFloat("muffler length", &x.mufflerLength, 0.005f, 0.1f, 1.2f, "%.3f m");
      ch |= pipeEdit("tailpipe", x.tailpipe);
      ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Intake")) {
      auto& in = a.cfg.intake;
      if (ImGui::Button("typical for this engine")) { in = defaultIntake(e); ch = true; }
      ch |= pipeEdit("runner (each cylinder)", in.runner);
      ch |= ImGui::DragFloat("plenum volume", &in.plenumVolume, 0.0001f, 0.0003f, 0.02f, "%.4f m3");
      ch |= ImGui::DragFloat("throttle diameter", &in.throttleDiameter, 0.0005f, 0.02f, 0.12f, "%.4f m");
      ch |= pipeEdit("duct", in.duct);
      ch |= ImGui::DragFloat("airbox volume", &in.airboxVolume, 0.0002f, 0.001f, 0.04f, "%.4f m3");
      ch |= pipeEdit("snorkel", in.snorkel);
      ImGui::TextDisabled("Manifold pressure follows load; the throttle closes acoustically once the flow chokes.");
      ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Car")) {
      auto& c = a.cfg.car;
      int ng = (int)c.gearRatios.size();
      if (ImGui::SliderInt("gears", &ng, 1, 8)) { c.gearRatios.resize(ng, c.gearRatios.empty() ? 1.f : c.gearRatios.back() * 0.85f); ch = true; }
      for (int i = 0; i < ng; ++i) { ImGui::PushID(i); char l[16]; std::snprintf(l, sizeof l, "gear %d", i + 1); ch |= ImGui::DragFloat(l, &c.gearRatios[i], 0.01f, 0.3f, 6.f); ImGui::PopID(); }
      ch |= ImGui::DragFloat("final drive", &c.finalDrive, 0.01f, 1.5f, 8.f);
      ch |= ImGui::DragFloat("wheel radius", &c.wheelRadius, 0.001f, 0.2f, 0.5f, "%.3f m");
      ch |= ImGui::DragFloat("mass", &c.mass, 5, 100, 4000, "%.0f kg");
      ch |= ImGui::DragFloat("CdA", &c.cdA, 0.005f, 0.2f, 1.5f, "%.3f m2");
      ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Combustion")) {
      auto& b = a.cfg.combustion;
      ch |= ImGui::SliderFloat("variation at idle", &b.covIdle, 0, 0.3f);
      ch |= ImGui::SliderFloat("variation at load", &b.covLoad, 0, 0.2f);
      ch |= ImGui::SliderFloat("flow noise", &b.noise, 0, 4);
      auto& f = a.cfg.engine.fuel;
      int sys = int(f.system);
      if (ImGui::Combo("fuel system", &sys, "carburettor\0port injection\0direct injection\0")) { f.system = FuelSystem(sys); ch = true; }
      if (f.system != FuelSystem::Carburettor) {
        ch |= ImGui::Checkbox("fuel cut on overrun", &f.overrunCut);
        ch |= ImGui::SliderFloat("overrun spark retard (pops map)", &f.overrunRetardDeg, 0, 80, "%.0f deg");
        int lim = int(f.limiter);
        if (ImGui::Combo("limiter cuts", &lim, "fuel\0spark\0")) { f.limiter = CutMode(lim); ch = true; }
      }
      if (!f.source.empty()) ImGui::TextWrapped("source: %s", f.source.c_str());
      ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem("Turbo")) {
      auto& t = a.cfg.turbo;
      ch |= ImGui::Checkbox("turbo fitted", &t.fitted);
      if (t.fitted) {
        ch |= ImGui::DragFloat("compressor wheel", &t.compressorDiameter, 0.0005f, 0.03f, 0.1f, "%.4f m");
        ch |= ImGui::DragFloat("turbine A/R", &t.turbineAR, 0.01f, 0.3f, 1.5f, "%.2f");
        ch |= ImGui::SliderInt("main blades", &t.mainBlades, 4, 12);
        ch |= ImGui::SliderInt("splitter blades", &t.splitterBlades, 0, 12);
        ch |= ImGui::DragFloat("wastegate boost", &t.wastegateBoostPa, 1000.f, 20000.f, 250000.f, "%.0f Pa");
        ch |= ImGui::Checkbox("blow-off valve", &t.blowOffValve);
        ImGui::TextDisabled("A bigger wheel lags more (inertia ~ diameter^5).");
      }
      ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
  }
  if (ch) a.editTime = now;
  if (a.editTime >= 0 && now - a.editTime > 0.2) { sendConfig(a); a.editTime = -1; }
  if (!a.cfgError.empty()) ImGui::TextColored(ImVec4(1, 0.45f, 0.35f, 1), "%s", a.cfgError.c_str());

  ImGui::SeparatorText("Save");
  ImGui::SetNextItemWidth(180);
  ImGui::InputText("##name", a.saveName, sizeof a.saveName);
  ImGui::SameLine();
  if (ImGui::Button("save preset")) {
    a.cfg.name = a.saveName;
    std::string where;
    platformSaveText(std::string(a.saveName) + ".json", serializeConfig(a.cfg), &where);
    setStatus(a, "saved " + where, now);
    scanPresets(a);
  }
}

void appFrame(App& a, float dt, double now) {
  a.audio.synth.pollConfig();
  es::Meters m;
  while (a.audio.synth.readMeters(m)) a.meters = m;
  driveControls(a, dt);
  // feed the live spectrogram
  while (size_t n = a.audio.scope.pop(a.scratch.data(), a.scratch.size()))
    a.live.push(a.scratch.data(), int(n), a.meters.state.rpm, a.cfg.engine.cylinders);
  if (a.recording) {
    while (size_t n = a.audio.rec.pop(a.scratch.data(), a.scratch.size()))
      a.recBuf.insert(a.recBuf.end(), a.scratch.begin(), a.scratch.begin() + n);
  }

  const ImGuiViewport* vp = ImGui::GetMainViewport();
  ImGui::SetNextWindowPos(vp->WorkPos);
  ImGui::SetNextWindowSize(vp->WorkSize);
  ImGui::Begin("engine_sound", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                                            ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoSavedSettings);
  if (!a.audioRunning) {
#ifdef __EMSCRIPTEN__
    if (ImGui::Button("Start audio", ImVec2(200, 40))) appStartAudio(a);
#endif
    if (!a.audioError.empty()) ImGui::TextColored(ImVec4(1, 0.4f, 0.3f, 1), "audio: %s", a.audioError.c_str());
  }
  const float left = 330, right = 400;
  ImGui::BeginChild("left", ImVec2(left, 0), ImGuiChildFlags_Borders);
  panelDrive(a, now);
  ImGui::EndChild();
  ImGui::SameLine();
  ImGui::BeginChild("centre", ImVec2(ImGui::GetContentRegionAvail().x - right - 8, 0), ImGuiChildFlags_Borders);
  panelAnalysis(a);
  ImGui::EndChild();
  ImGui::SameLine();
  ImGui::BeginChild("right", ImVec2(0, 0), ImGuiChildFlags_Borders);
  panelEditors(a, now);
  ImGui::EndChild();
  ImGui::End();
}

#include "es/io/Wav.h"
bool esWriteWav(const std::string& path, const std::vector<float>& stereo) {
  return es::wav::writeFloat(path, stereo.data(), stereo.size() / 2, 2, 48000);
}
