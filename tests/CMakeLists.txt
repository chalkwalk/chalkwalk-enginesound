file(GLOB ES_SOUND_TEST_SRC CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test_*.cpp)
add_executable(es_sound_tests ${ES_SOUND_TEST_SRC})
target_link_libraries(es_sound_tests PRIVATE es::core es::io es_render_lib doctest)
target_compile_definitions(es_sound_tests PRIVATE ES_SOUND_DIR="${PROJECT_SOURCE_DIR}")
add_test(NAME es_sound_tests COMMAND es_sound_tests)

# the fast engine without the full model: this links only if it needs none of it
add_executable(es_direct_alone direct_alone.cpp)
target_link_libraries(es_direct_alone PRIVATE chalkwalk::enginesound_direct)
add_test(NAME es_direct_alone COMMAND es_direct_alone ${PROJECT_SOURCE_DIR}/presets/direct/i6.esd)

# the example, which the manual shows
add_executable(es_one_engine ${PROJECT_SOURCE_DIR}/examples/one_engine.cpp)
target_link_libraries(es_one_engine PRIVATE chalkwalk::enginesound es::io)
add_test(NAME es_one_engine COMMAND es_one_engine ${PROJECT_SOURCE_DIR}/presets/i6.json ${CMAKE_CURRENT_BINARY_DIR}/one_engine.wav)
