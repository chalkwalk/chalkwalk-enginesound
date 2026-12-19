add_library(es_io STATIC src/Wav.cpp)
add_library(es::io ALIAS es_io)
target_include_directories(es_io PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(es_io PRIVATE -Wall -Wextra)
