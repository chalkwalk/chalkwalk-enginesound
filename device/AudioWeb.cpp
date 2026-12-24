// Browser audio: the Synth runs inside an Emscripten Wasm Audio Worklet, on the
// audio rendering thread, in 128-frame quanta. (The sound app's and the game's.)
#include "Audio.h"
#include "AudioShared.h"
#include <emscripten.h>
#include <emscripten/webaudio.h>
#include <string>
#include <vector>

namespace {
EMSCRIPTEN_WEBAUDIO_T gCtx = 0;
alignas(16) uint8_t gStack[256 * 1024];
float gInter[2 * 128];
AudioShared* gShared = nullptr;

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
  // (a browser holds sound back until the page is touched)
  EM_ASM({
    const ctx = emscriptenGetAudioObject($0);
    for (const e of ['keydown', 'pointerdown', 'touchend']) addEventListener(e, () => { if (ctx.state != 'running') ctx.resume(); }, true);
  }, gCtx);
  return true;
}

void audioStop() {}
