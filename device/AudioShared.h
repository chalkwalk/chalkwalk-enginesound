#pragma once
#include "Ring.h"
#include "es/Synth.h"
#include <atomic>
#include <vector>

// Everything the audio thread touches. The Synth does the sound; the rest
// feeds analysis and recording, and plays a reference for A/B (instead of the
// model, never mixed into it).
struct AudioShared {
  es::Synth synth{48000.f, 2};
  Ring scope{1 << 17};    // mono model output, for the spectrogram
  Ring rec{1 << 21};      // interleaved stereo, while recording
  std::atomic<bool> recording{false};
  std::atomic<const std::vector<float>*> ref{nullptr};  // never freed while the app runs
  std::atomic<bool> refPlay{false};
  std::atomic<size_t> refPos{0};
  std::atomic<int> lateCallbacks{0};
  std::atomic<float> dspLoad{0.f};  // fraction of the callback's time budget
  std::atomic<bool> held{false};        // silent, the model stopped where it is (a paused game); fades either way
  float holdGain = 1.f;                 // (the audio thread's)
  float L[4096], R[4096], mono[4096];

  // Fills `frames` of interleaved stereo. Called on the audio thread.
  void render(float* out, int frames);
};
