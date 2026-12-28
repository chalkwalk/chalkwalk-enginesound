# the fast engine, by itself: what one file of another car's sound needs, and nothing of the full model
set(ES_DIRECT_SRC src/Direct.cpp src/Echoes.cpp src/Clatter.cpp src/VentJet.cpp
    src/layers/Crash.cpp src/layers/Rolling.cpp src/layers/Tyres.cpp)
list(TRANSFORM ES_DIRECT_SRC PREPEND ${CMAKE_CURRENT_SOURCE_DIR}/)
add_library(es_direct STATIC ${ES_DIRECT_SRC})
add_library(chalkwalk::enginesound_direct ALIAS es_direct)
target_include_directories(es_direct PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(es_direct PRIVATE -Wall -Wextra)

file(GLOB_RECURSE ES_CORE_SRC CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
list(REMOVE_ITEM ES_CORE_SRC ${ES_DIRECT_SRC})
add_library(es_core STATIC ${ES_CORE_SRC})
add_library(es::core ALIAS es_core)
add_library(chalkwalk::enginesound ALIAS es_core)
target_link_libraries(es_core PUBLIC es_direct PRIVATE nlohmann_json::nlohmann_json)
target_compile_options(es_core PRIVATE -Wall -Wextra)
