# Each dependency: the target of the project that has this one inside it, if there is one; else the submodule under extern/; else fetched, the
# same version.
include(FetchContent)
set(FETCHCONTENT_QUIET ON)
set(ENGINESOUND_EXTERN ${CMAKE_CURRENT_LIST_DIR}/../extern)

# dir: set to where the sources are
function(enginesound_source name marker url tag dir)
  if(EXISTS ${ENGINESOUND_EXTERN}/${name}/${marker})
    get_filename_component(at ${ENGINESOUND_EXTERN}/${name} ABSOLUTE)
    set(${dir} ${at} PARENT_SCOPE)
    return()
  endif()
  # (SOURCE_SUBDIR names nothing: fetched, but not added)
  FetchContent_Declare(enginesound_${name} GIT_REPOSITORY ${url} GIT_TAG ${tag} GIT_SHALLOW TRUE SOURCE_SUBDIR no-such-folder)
  FetchContent_MakeAvailable(enginesound_${name})
  string(TOLOWER ${name} low)  # (as FetchContent names it)
  set(${dir} ${enginesound_${low}_SOURCE_DIR} PARENT_SCOPE)
endfunction()

if(NOT TARGET nlohmann_json::nlohmann_json)
  enginesound_source(json single_include/nlohmann/json.hpp https://github.com/nlohmann/json.git v3.11.3 json_dir)
  add_library(enginesound_json INTERFACE)
  add_library(nlohmann_json::nlohmann_json ALIAS enginesound_json)
  target_include_directories(enginesound_json SYSTEM INTERFACE ${json_dir}/single_include)
endif()

if(ENGINESOUND_BUILD_TESTS AND NOT TARGET doctest)
  enginesound_source(doctest doctest/doctest.h https://github.com/doctest/doctest.git v2.4.11 doctest_dir)
  add_library(doctest INTERFACE)
  target_include_directories(doctest INTERFACE ${doctest_dir})
endif()

if((ENGINESOUND_BUILD_APP OR ENGINESOUND_BUILD_AUDIO) AND NOT TARGET SDL3::SDL3-static)
  set(SDL_SHARED OFF CACHE BOOL "" FORCE)
  set(SDL_STATIC ON CACHE BOOL "" FORCE)
  set(SDL_TEST_LIBRARY OFF CACHE BOOL "" FORCE)
  enginesound_source(SDL include/SDL3/SDL.h https://github.com/libsdl-org/SDL.git release-3.2.30 sdl_dir)
  add_subdirectory(${sdl_dir} ${CMAKE_BINARY_DIR}/_deps/sdl3-build EXCLUDE_FROM_ALL)
endif()

if(ENGINESOUND_BUILD_APP AND NOT TARGET imgui)
  enginesound_source(imgui imgui.h https://github.com/ocornut/imgui.git v1.91.9b imgui_dir)
  add_library(imgui STATIC
    ${imgui_dir}/imgui.cpp ${imgui_dir}/imgui_draw.cpp
    ${imgui_dir}/imgui_tables.cpp ${imgui_dir}/imgui_widgets.cpp
    ${imgui_dir}/backends/imgui_impl_sdl3.cpp
    ${imgui_dir}/backends/imgui_impl_opengl3.cpp)
  target_include_directories(imgui PUBLIC ${imgui_dir} ${imgui_dir}/backends)
  target_link_libraries(imgui PUBLIC SDL3::SDL3-static)
  if(EMSCRIPTEN)
    target_compile_definitions(imgui PUBLIC IMGUI_IMPL_OPENGL_ES3)
  endif()
endif()
