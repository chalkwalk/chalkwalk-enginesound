// Browser audio: the Synth runs inside an Emscripten Wasm Audio Worklet, on the
// audio rendering thread, in 128-frame quanta. Plus the browser-side platform
// hooks (downloads, reference loading from JavaScript).
#include "App.h"
#include "Audio.h"
#include "AudioShared.h"
#include <emscripten.h>
#include <emscripten/webaudio.h>
#include <string>
#include <vector>

namespace {
EMSCRIPTEN_WEBAUDIO_T gCtx = 0;
alignas(16) uint8_t gStack[64 * 1024];
float gInter[2 * 128];
AudioShared* gShared = nullptr;
App* gApp = nullptr;

bool process(int, const AudioSampleFrame*, int numOutputs, AudioSampleFrame* outputs, int, const AudioParamFrame*,
             void*) {
  if (numOutputs < 1) return true;
  const int n = 128;
  gShared->render(gInter, n);
  AudioSampleFrame& o = outputs[0];
  for (int i = 0; i < n; ++i) {
    o.data[i] = gInter[2 * i];
    if (o.numberOfChannels > 1) o.data[n + i] = gInter[2 * i + 1];
  }
  return true;
}

void procCreated(EMSCRIPTEN_WEBAUDIO_T ctx, bool ok, void*) {
  if (!ok) { EM_ASM(console.error("engine_sound: worklet processor creation failed")); return; }
  int outCh[1] = {2};
  EmscriptenAudioWorkletNodeCreateOptions opts = {};
  opts.numberOfInputs = 0;
  opts.numberOfOutputs = 1;
  opts.outputChannelCounts = outCh;
  EMSCRIPTEN_AUDIO_WORKLET_NODE_T node = emscripten_create_wasm_audio_worklet_node(ctx, "es-proc", &opts, &process, nullptr);
  emscripten_audio_node_connect(node, ctx, 0, 0);
}

void threadStarted(EMSCRIPTEN_WEBAUDIO_T ctx, bool ok, void*) {
  if (!ok) { EM_ASM(console.error("engine_sound: audio worklet thread failed (is the page cross-origin isolated?)")); return; }
  WebAudioWorkletProcessorCreateOptions opts = {};
  opts.name = "es-proc";
  emscripten_create_wasm_audio_worklet_processor_async(ctx, &opts, &procCreated, nullptr);
}
}  // namespace

bool audioStart(AudioShared& a, const char** err) {
  if (!EM_ASM_INT(return (typeof crossOriginIsolated !== 'undefined' && crossOriginIsolated) ? 1 : 0;)) {
    *err = "page is not cross-origin isolated; serve it with tools/serve-local";
    return false;
  }
  gShared = &a;
  EmscriptenWebAudioCreateAttributes attrs = {};
  attrs.latencyHint = "interactive";
  attrs.sampleRate = 48000;
  gCtx = emscripten_create_audio_context(&attrs);
  emscripten_start_wasm_audio_worklet_thread_async(gCtx, gStack, sizeof gStack, &threadStarted, nullptr);
  emscripten_resume_audio_context_sync(gCtx);
  return true;
}

void audioStop() {}

std::string platformPresetDir() { return "/presets"; }

static void download(const std::string& name, const void* data, size_t len, const char* mime) {
  EM_ASM({
    const bytes = HEAPU8.slice($1, $1 + $2);
    const blob = new Blob([bytes], {type: UTF8ToString($3)});
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = UTF8ToString($0);
    document.body.appendChild(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  }, name.c_str(), data, len, mime);
}

void platformSaveText(const std::string& name, const std::string& text, std::string* where) {
  download(name, text.data(), text.size(), "application/json");
  *where = name + " (download)";
}

void platformSaveWav(const std::string& name, const std::vector<float>& stereo, std::string* where) {
  const std::string tmp = "/tmp/" + name;
  extern bool esWriteWav(const std::string&, const std::vector<float>&);
  esWriteWav(tmp, stereo);
  FILE* f = std::fopen(tmp.c_str(), "rb");
  std::vector<unsigned char> b;
  if (f) { int ch; while ((ch = std::fgetc(f)) != EOF) b.push_back((unsigned char)ch); std::fclose(f); }
  std::remove(tmp.c_str());
  download(name, b.data(), b.size(), "audio/wav");
  *where = name + " (download)";
}

void webSetApp(App* a) { gApp = a; }

extern "C" EMSCRIPTEN_KEEPALIVE void es_load_reference(const char* name, const unsigned char* wav, int wavLen,
                                                       const char* csv) {
  if (!gApp) return;
  std::vector<unsigned char> bytes(wav, wav + wavLen);
  appLoadReference(*gApp, name, bytes, csv ? csv : "");
}
