cmake_minimum_required(VERSION 3.22)
project(chalkwalk_enginesound VERSION 0.1.0 LANGUAGES C CXX)

# The sound of an engine from its geometry. Targets:
#   chalkwalk::enginesound         the full model (engine_core/), and the fast one with it
#   chalkwalk::enginesound_direct  the fast one alone (es/Direct.h): no dependencies
#   chalkwalk::enginesound_audio   plays an es::Synth on the sound card or in the browser (device/; SDL3)
# The lab app, the renderer and the tests are built only when this is the top-level project, unless asked for.
set(ENGINESOUND_TOP_LEVEL ${PROJECT_IS_TOP_LEVEL})
option(ENGINESOUND_BUILD_APP "Build the lab app (SDL3, Dear ImGui)" ${ENGINESOUND_TOP_LEVEL})
option(ENGINESOUND_BUILD_AUDIO "Build the sound device library (SDL3)" ${ENGINESOUND_BUILD_APP})
option(ENGINESOUND_BUILD_RENDER "Build the offline renderer (native only)" ${ENGINESOUND_TOP_LEVEL})
option(ENGINESOUND_BUILD_TESTS "Build the tests (native only)" ${ENGINESOUND_TOP_LEVEL})

if(ENGINESOUND_TOP_LEVEL)
  if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo)
  endif()
  if(EMSCRIPTEN)
    # Wasm Audio Worklets need shared memory: every object, dependencies included, is compiled with atomics
    add_compile_options(-sWASM_WORKERS=1)
    add_link_options(-sWASM_WORKERS=1)
  endif()
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
include(cmake/Deps.cmake)
set(ENGINESOUND_WARNINGS $<IF:$<CXX_COMPILER_ID:MSVC>,/W3,-Wall;-Wextra>)

# (for a project that has this one inside it)
set(ENGINESOUND_PRESET_DIR ${CMAKE_CURRENT_SOURCE_DIR}/presets CACHE INTERNAL "the engines' presets")

add_subdirectory(engine_core)
add_subdirectory(io)
if(ENGINESOUND_BUILD_AUDIO OR ENGINESOUND_BUILD_APP)
  add_subdirectory(device)
endif()
if(NOT EMSCRIPTEN AND (ENGINESOUND_BUILD_RENDER OR ENGINESOUND_BUILD_TESTS))
  add_subdirectory(render)
endif()
if(NOT EMSCRIPTEN AND ENGINESOUND_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
if(ENGINESOUND_BUILD_APP)
  add_subdirectory(app)
endif()
