#pragma once
// The handful of GL calls the app makes itself, loaded through SDL so the same
// code runs on desktop GL 3.3 and on WebGL2.
#include <SDL3/SDL.h>

namespace gl {
using GLuint = unsigned int; using GLint = int; using GLenum = unsigned int; using GLsizei = int;
using GLfloat = float; using GLbitfield = unsigned int;
constexpr GLenum TEXTURE_2D = 0x0DE1, RGBA = 0x1908, UNSIGNED_BYTE = 0x1401, TEXTURE_MIN_FILTER = 0x2801,
                 TEXTURE_MAG_FILTER = 0x2800, LINEAR = 0x2601, NEAREST = 0x2600, TEXTURE_WRAP_S = 0x2802,
                 TEXTURE_WRAP_T = 0x2803, REPEAT = 0x2901, CLAMP_TO_EDGE = 0x812F, UNPACK_ALIGNMENT = 0x0CF5,
                 COLOR_BUFFER_BIT = 0x4000, RGBA8 = 0x8058;
struct Api {
  void (*GenTextures)(GLsizei, GLuint*);
  void (*DeleteTextures)(GLsizei, const GLuint*);
  void (*BindTexture)(GLenum, GLuint);
  void (*TexParameteri)(GLenum, GLenum, GLint);
  void (*TexImage2D)(GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void*);
  void (*TexSubImage2D)(GLenum, GLint, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, const void*);
  void (*PixelStorei)(GLenum, GLint);
  void (*Viewport)(GLint, GLint, GLsizei, GLsizei);
  void (*ClearColor)(GLfloat, GLfloat, GLfloat, GLfloat);
  void (*Clear)(GLbitfield);
  void (*ReadPixels)(GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void*);
};
inline Api& api() { static Api a{}; return a; }
inline bool load() {
  Api& a = api();
  auto L = [](const char* n) { return SDL_GL_GetProcAddress(n); };
  a.GenTextures = (decltype(a.GenTextures))L("glGenTextures");
  a.DeleteTextures = (decltype(a.DeleteTextures))L("glDeleteTextures");
  a.BindTexture = (decltype(a.BindTexture))L("glBindTexture");
  a.TexParameteri = (decltype(a.TexParameteri))L("glTexParameteri");
  a.TexImage2D = (decltype(a.TexImage2D))L("glTexImage2D");
  a.TexSubImage2D = (decltype(a.TexSubImage2D))L("glTexSubImage2D");
  a.PixelStorei = (decltype(a.PixelStorei))L("glPixelStorei");
  a.Viewport = (decltype(a.Viewport))L("glViewport");
  a.ClearColor = (decltype(a.ClearColor))L("glClearColor");
  a.Clear = (decltype(a.Clear))L("glClear");
  a.ReadPixels = (decltype(a.ReadPixels))L("glReadPixels");
  return a.GenTextures && a.TexSubImage2D && a.Clear;
}
}  // namespace gl
