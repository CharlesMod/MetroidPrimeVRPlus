cmake_minimum_required(VERSION 3.20)
project(MetroidPrimeVRPlus VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/W4 /permissive-)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(primevr_engine STATIC
    engine/vr_core/pose_predictor.cpp
    engine/vr_core/hmd_profiles.cpp
    engine/vr_core/jit_pacer.cpp
    engine/stream_protocol/packetizer.cpp
    engine/stream_protocol/udp_transport.cpp
    engine/hd_assets/material_registry.cpp
    engine/hd_assets/oot_pack_scanner.cpp
    engine/renderer_vk/vk_dynamic_loader.cpp
    engine/renderer_vk/multiview_pbr_pipeline.cpp
    engine/renderer_vk/late_latch_ubo.cpp
    engine/renderer_vk/stereo_smoke_renderer.cpp
    engine/hmd_backends/lens_distortion.cpp
    engine/hmd_backends/direct_display_backend.cpp
    engine/hmd_backends/openvr_backend.cpp
    engine/hmd_backends/quest_stream_backend.cpp
    engine/prime_bridge/prime_vr_bridge.cpp
    engine/prime_bridge/prime_txtr_hook.cpp
    engine/prime_bridge/prime_game_loop.cpp
    engine/prime_bridge/ciso_reader.cpp
    engine/prime_bridge/pak_reader.cpp
    engine/launcher/oot_vr_plugin.cpp
    engine/launcher/z64_rom_reader.cpp
)

target_include_directories(primevr_engine PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/engine
)

if(WIN32)
    target_link_libraries(primevr_engine PUBLIC ws2_32)
else()
    find_package(Threads REQUIRED)
    target_link_libraries(primevr_engine PUBLIC ${CMAKE_DL_LIBS} Threads::Threads)
endif()

add_library(primevr_quest_core STATIC
    quest_client/src/atw_reprojector.cpp
    quest_client/src/av1_decoder.cpp
    quest_client/src/quest_session.cpp
)
target_include_directories(primevr_quest_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/quest_client/src
)
target_link_libraries(primevr_quest_core PUBLIC primevr_engine)

# Executables & Tests
enable_testing()

add_executable(engine_tests tests/engine_tests.cpp)
target_link_libraries(engine_tests PRIVATE primevr_engine)
add_test(NAME engine_tests COMMAND engine_tests)

add_executable(renderer_vk_test tests/renderer_vk_test.cpp)
target_link_libraries(renderer_vk_test PRIVATE primevr_engine)
add_test(NAME renderer_vk_test COMMAND renderer_vk_test)

add_executable(prime_bridge_test tests/prime_bridge_test.cpp)
target_link_libraries(prime_bridge_test PRIVATE primevr_engine)
add_test(NAME prime_bridge_test COMMAND prime_bridge_test)

add_executable(hmd_backends_test tests/hmd_backends_test.cpp)
target_link_libraries(hmd_backends_test PRIVATE primevr_engine)
add_test(NAME hmd_backends_test COMMAND hmd_backends_test)

add_executable(game_loop_test tests/game_loop_test.cpp)
target_link_libraries(game_loop_test PRIVATE primevr_engine)
add_test(NAME game_loop_test COMMAND game_loop_test)

add_executable(latency_and_launcher_test tests/latency_and_launcher_test.cpp)
target_link_libraries(latency_and_launcher_test PRIVATE primevr_engine)
add_test(NAME latency_and_launcher_test COMMAND latency_and_launcher_test)

add_executable(prime_disc_smoke_test tests/prime_disc_smoke_test.cpp)
target_link_libraries(prime_disc_smoke_test PRIVATE primevr_engine)
add_test(NAME prime_disc_smoke_test COMMAND prime_disc_smoke_test)

add_executable(oot_smoke_test tests/oot_smoke_test.cpp)
target_link_libraries(oot_smoke_test PRIVATE primevr_engine)
add_test(NAME oot_smoke_test COMMAND oot_smoke_test)

add_executable(stereo_smoke_demo tools/stereo_smoke_demo.cpp)
target_link_libraries(stereo_smoke_demo PRIVATE primevr_engine)

add_executable(vr_launcher tools/vr_launcher.cpp)
target_link_libraries(vr_launcher PRIVATE primevr_engine)

add_executable(quest_client_test quest_client/tests/quest_client_test.cpp)
target_link_libraries(quest_client_test PRIVATE primevr_quest_core)
add_test(NAME quest_client_test COMMAND quest_client_test)

add_executable(stream_bench tools/stream_bench.cpp)
target_link_libraries(stream_bench PRIVATE primevr_engine)
