#pragma once
#include "AudioShared.h"
#include "Spectrogram.h"
#include "es/CarConfig.h"
#include "es/Synth.h"
#include <SDL3/SDL.h>
#include <memory>
#include <string>
#include <vector>

struct App {
  AudioShared audio;
  bool audioRunning = false;
  std::string audioError;

  es::CarConfig cfg;
  std::string cfgError;
  double editTime = -1;  // seconds of the last edit not yet sent; <0 = none
  std::vector<std::string> presetNames, presetPaths;
  int presetIdx = 0;
  char saveName[64] = "my_engine";

  // driving
  float throttle = 0, brake = 0, clutchPedal = 1;
  int gear = 0, pendingGear = -1;
  float shiftTimer = 0;
  bool autoClutch = true;
  bool forcedManual = false;
  float forcedRpm = 3000, forcedLoad = 0.8f;
  SDL_Gamepad* pad = nullptr;

  int listener = 0;
  float masterGain = 0.3f;
  es::LayerControl layers[es::kMaxLayers];
  es::Meters meters;

  // analysis
  Spectrogram live{940, 1024};
  bool showOrders = true;
  std::vector<float> scratch = std::vector<float>(1 << 16);

  // reference (A/B, drag-and-drop)
  struct Ref {
    std::string name;
    const std::vector<float>* audio = nullptr;  // kept alive in `refStore`
    std::unique_ptr<Spectrogram> spec;
    std::vector<float> t, rpm, load;            // optional .rpm.csv sidecar
    float seconds = 0;
  } ref;
  std::vector<std::unique_ptr<std::vector<float>>> refStore;
  bool followRef = false;
  float refLoad = 1.f;

  // recording
  std::vector<float> recBuf;
  bool recording = false;
  std::string status;
  double statusTime = -10;
};

void appInit(App&);
void appEvent(App&, const SDL_Event&);
void appFrame(App&, float dt, double now);
void appStartAudio(App&);
// Platform hooks (native writes files; the browser downloads them).
void platformSaveText(const std::string& name, const std::string& text, std::string* where);
void platformSaveWav(const std::string& name, const std::vector<float>& stereo, std::string* where);
std::string platformPresetDir();
// Load a reference from bytes (+ optional rpm CSV text). Shared by drag-drop paths.
void appLoadReference(App&, const std::string& name, const std::vector<unsigned char>& wavBytes,
                      const std::string& rpmCsv);
