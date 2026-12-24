// The sound app's browser side: downloads, and reference loading from JavaScript.
#include "App.h"
#include <emscripten.h>
#include <cstdio>
#include <string>
#include <vector>

static App* gApp = nullptr;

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
