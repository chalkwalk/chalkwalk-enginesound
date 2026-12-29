set(ES_APP_SRC main.cpp Ui.cpp Spectrogram.cpp)
if(EMSCRIPTEN)
  list(APPEND ES_APP_SRC PlatformWeb.cpp)
endif()
add_executable(es-app ${ES_APP_SRC})
target_link_libraries(es-app PRIVATE es::core es::io es_audio imgui SDL3::SDL3-static)
target_compile_options(es-app PRIVATE ${ENGINESOUND_WARNINGS})
if(NOT EMSCRIPTEN)
  target_compile_definitions(es-app PRIVATE ES_PRESET_DIR="${PROJECT_SOURCE_DIR}/presets"
                                            ES_RECORD_DIR="${PROJECT_SOURCE_DIR}/recordings")
endif()
if(EMSCRIPTEN)
  configure_file(${PROJECT_SOURCE_DIR}/web/isolate.js ${CMAKE_CURRENT_BINARY_DIR}/isolate.js COPYONLY)
  set_target_properties(es-app PROPERTIES OUTPUT_NAME "index" SUFFIX ".html")
  target_link_options(es-app PRIVATE
    -sAUDIO_WORKLET=1 -sWASM_WORKERS=1 -sUSE_WEBGL2=1 -sMIN_WEBGL_VERSION=2 -sMAX_WEBGL_VERSION=2
    -sALLOW_MEMORY_GROWTH=1 -sINITIAL_MEMORY=268435456 -sSTACK_SIZE=1048576
    -sEXPORTED_FUNCTIONS=_main,_malloc,_free,_es_load_reference
    -sEXPORTED_RUNTIME_METHODS=ccall,HEAPU8,UTF8ToString
    --embed-file ${PROJECT_SOURCE_DIR}/presets@/presets
    --shell-file ${PROJECT_SOURCE_DIR}/web/shell.html
    -sMINIFY_HTML=0)
endif()
