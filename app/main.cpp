// engine_sound app: SDL3 + OpenGL + Dear ImGui, native and WebAssembly.
#include "App.h"
#include "Audio.h"
#include "Gl.h"
#include "es/io/Wav.h"
#include "imgui.h"
#include "imgui_impl_opengl3.h"
#include "imgui_impl_sdl3.h"
#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <vector>
#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif

namespace fs = std::filesystem;

#ifndef __EMSCRIPTEN__
std::string platformPresetDir() { return ES_PRESET_DIR; }
void platformSaveText(const std::string& name, const std::string& text, std::string* where) {
  fs::path p = fs::path(ES_PRESET_DIR) / name;
  std::ofstream(p) << text;
  *where = p.string();
}
void platformSaveWav(const std::string& name, const std::vector<float>& stereo, std::string* where) {
  fs::path dir = fs::path(ES_RECORD_DIR);
  fs::create_directories(dir);
  fs::path p = dir / name;
  es::wav::writeFloat(p.string(), stereo.data(), stereo.size() / 2, 2, 48000);
  *where = p.string();
}
#endif

struct Ctx {
  SDL_Window* win = nullptr;
  SDL_GLContext gl = nullptr;
  App* app = nullptr;
  bool quit = false;
  uint64_t last = 0;
  double start = 0;
};

static void frame(void* p) {
  Ctx& c = *static_cast<Ctx*>(p);
  SDL_Event ev;
  while (SDL_PollEvent(&ev)) {
    ImGui_ImplSDL3_ProcessEvent(&ev);
    if (ev.type == SDL_EVENT_QUIT) c.quit = true;
    appEvent(*c.app, ev);
  }
  const uint64_t now = SDL_GetTicksNS();
  const float dt = c.last ? float(now - c.last) * 1e-9f : 1.f / 60.f;
  c.last = now;
  ImGui_ImplOpenGL3_NewFrame();
  ImGui_ImplSDL3_NewFrame();
  ImGui::NewFrame();
  appFrame(*c.app, std::min(dt, 0.1f), now * 1e-9);
  ImGui::Render();
  int w, h;
  SDL_GetWindowSizeInPixels(c.win, &w, &h);
  auto& g = gl::api();
  g.Viewport(0, 0, w, h);
  g.ClearColor(0.06f, 0.06f, 0.08f, 1);
  g.Clear(gl::COLOR_BUFFER_BIT);
  ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
#ifndef __EMSCRIPTEN__
  // ES_SCREENSHOT=path.ppm: after ES_SCREENSHOT_AFTER seconds (default 4), save the frame and quit.
  static const char* shot = SDL_getenv("ES_SCREENSHOT");
  static double shotAt = SDL_getenv("ES_SCREENSHOT_AFTER") ? SDL_atof(SDL_getenv("ES_SCREENSHOT_AFTER")) : 4.0;
  if (shot && now * 1e-9 - c.start > shotAt && g.ReadPixels) {
    std::vector<unsigned char> px(size_t(w) * h * 4);
    g.ReadPixels(0, 0, w, h, gl::RGBA, gl::UNSIGNED_BYTE, px.data());
    if (FILE* f = std::fopen(shot, "wb")) {
      std::fprintf(f, "P6 %d %d 255\n", w, h);
      for (int y = h - 1; y >= 0; --y)
        for (int x = 0; x < w; ++x) std::fwrite(&px[(size_t(y) * w + x) * 4], 1, 3, f);
      std::fclose(f);
    }
    c.quit = true;
  }
#endif
  SDL_GL_SwapWindow(c.win);
}

int main(int, char**) {
  SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, "512");
  if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMEPAD)) {
    std::fprintf(stderr, "SDL_Init: %s\n", SDL_GetError());
    return 1;
  }
#ifdef __EMSCRIPTEN__
  const char* glsl = "#version 300 es";
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
#else
  const char* glsl = "#version 330 core";
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
#endif
  SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
  static Ctx c;
  c.win = SDL_CreateWindow("Engine sound lab", 1500, 900, SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIGH_PIXEL_DENSITY);
  if (!c.win) { std::fprintf(stderr, "window: %s\n", SDL_GetError()); return 1; }
  c.gl = SDL_GL_CreateContext(c.win);
  if (!c.gl) { std::fprintf(stderr, "GL context: %s\n", SDL_GetError()); return 1; }
  SDL_GL_MakeCurrent(c.win, c.gl);
  SDL_GL_SetSwapInterval(1);
  if (!gl::load()) { std::fprintf(stderr, "GL functions missing\n"); return 1; }

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGui::GetIO().IniFilename = nullptr;
  ImGui::StyleColorsDark();
  ImGui::GetStyle().FrameRounding = 3;
  ImGui_ImplSDL3_InitForOpenGL(c.win, c.gl);
  ImGui_ImplOpenGL3_Init(glsl);

  static App app;
  c.app = &app;
#ifdef __EMSCRIPTEN__
  extern void webSetApp(App*);
  webSetApp(&app);
#endif
  appInit(app);
  c.start = SDL_GetTicksNS() * 1e-9;
#ifdef __EMSCRIPTEN__
  // ?autostart: start audio without the button (for headless checks; browsers
  // still require an autoplay permission or a prior gesture).
  if (EM_ASM_INT(return location.search.indexOf('autostart') >= 0 ? 1 : 0;)) appStartAudio(app);
  emscripten_set_main_loop_arg(frame, &c, 0, true);
#else
  appStartAudio(app);
  while (!c.quit) frame(&c);
  audioStop();
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplSDL3_Shutdown();
  ImGui::DestroyContext();
  SDL_GL_DestroyContext(c.gl);
  SDL_DestroyWindow(c.win);
  SDL_Quit();
#endif
  return 0;
}
