#pragma once
struct AudioShared;
// Starts audio on its own thread (SDL3 natively, an AudioWorklet in the
// browser). Returns false and fills `err` on failure.
bool audioStart(AudioShared&, const char** err);
void audioStop();
