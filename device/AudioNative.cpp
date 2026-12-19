#include "Audio.h"
#include "AudioShared.h"
#include <SDL3/SDL.h>
#include <vector>

namespace {
SDL_AudioStream* gStream = nullptr;
std::vector<float> gBuf(8192 * 2);

void SDLCALL callback(void* user, SDL_AudioStream* stream, int additional, int) {
  auto* a = static_cast<AudioShared*>(user);
  int frames = additional / int(2 * sizeof(float));
  while (frames > 0) {
    const int n = frames < 8192 ? frames : 8192;
    a->render(gBuf.data(), n);
    SDL_PutAudioStreamData(stream, gBuf.data(), n * 2 * int(sizeof(float)));
    frames -= n;
  }
}
}  // namespace

bool audioStart(AudioShared& a, const char** err) {
  SDL_AudioSpec spec{SDL_AUDIO_F32, 2, 48000};
  gStream = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, callback, &a);
  if (!gStream) { *err = SDL_GetError(); return false; }
  SDL_ResumeAudioStreamDevice(gStream);
  return true;
}

void audioStop() {
  if (gStream) SDL_DestroyAudioStream(gStream);
  gStream = nullptr;
}
