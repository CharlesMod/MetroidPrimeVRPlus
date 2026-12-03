CXX := g++
CXXFLAGS := -std=c++20 -O2 -Wall -Wextra -Wpedantic -Iengine

CORE_SRCS := \
	engine/vr_core/pose_predictor.cpp \
	engine/vr_core/hmd_profiles.cpp \
	engine/stream_protocol/packetizer.cpp \
	engine/stream_protocol/udp_transport.cpp \
	engine/hd_assets/material_registry.cpp

HMD_SRCS := \
	engine/vr_core/hmd_profiles.cpp \
	engine/vr_core/pose_predictor.cpp \
	engine/stream_protocol/packetizer.cpp \
	engine/stream_protocol/udp_transport.cpp \
	engine/hmd_backends/lens_distortion.cpp \
	engine/hmd_backends/direct_display_backend.cpp \
	engine/hmd_backends/openvr_backend.cpp \
	engine/hmd_backends/quest_stream_backend.cpp

VK_SRCS := \
	engine/renderer_vk/vk_dynamic_loader.cpp \
	engine/renderer_vk/multiview_pbr_pipeline.cpp

BRIDGE_SRCS := \
	engine/prime_bridge/prime_vr_bridge.cpp \
	engine/prime_bridge/prime_txtr_hook.cpp

ALL_ENGINE_SRCS := \
	engine/vr_core/pose_predictor.cpp \
	engine/vr_core/hmd_profiles.cpp \
	engine/vr_core/jit_pacer.cpp \
	engine/stream_protocol/packetizer.cpp \
	engine/stream_protocol/udp_transport.cpp \
	engine/hd_assets/material_registry.cpp \
	engine/hd_assets/oot_pack_scanner.cpp \
	engine/renderer_vk/vk_dynamic_loader.cpp \
	engine/renderer_vk/multiview_pbr_pipeline.cpp \
	engine/renderer_vk/late_latch_ubo.cpp \
	engine/renderer_vk/stereo_smoke_renderer.cpp \
	engine/hmd_backends/lens_distortion.cpp \
	engine/hmd_backends/direct_display_backend.cpp \
	engine/hmd_backends/openvr_backend.cpp \
	engine/hmd_backends/quest_stream_backend.cpp \
	engine/prime_bridge/prime_vr_bridge.cpp \
	engine/prime_bridge/prime_txtr_hook.cpp \
	engine/prime_bridge/prime_game_loop.cpp \
	engine/prime_bridge/ciso_reader.cpp \
	engine/prime_bridge/pak_reader.cpp \
	engine/launcher/oot_vr_plugin.cpp \
	engine/launcher/z64_rom_reader.cpp

QUEST_SRCS := \
	quest_client/src/atw_reprojector.cpp \
	quest_client/src/av1_decoder.cpp \
	quest_client/src/quest_session.cpp

BUILD_DIR := build

.PHONY: all test bench clean

all: \
	$(BUILD_DIR)/engine_tests \
	$(BUILD_DIR)/renderer_vk_test \
	$(BUILD_DIR)/prime_bridge_test \
	$(BUILD_DIR)/quest_client_test \
	$(BUILD_DIR)/hmd_backends_test \
	$(BUILD_DIR)/game_loop_test \
	$(BUILD_DIR)/latency_and_launcher_test \
	$(BUILD_DIR)/prime_disc_smoke_test \
	$(BUILD_DIR)/oot_smoke_test \
	$(BUILD_DIR)/stereo_smoke_demo \
	$(BUILD_DIR)/vr_launcher \
	$(BUILD_DIR)/stream_bench

$(BUILD_DIR)/engine_tests: $(CORE_SRCS) tests/engine_tests.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(CORE_SRCS) tests/engine_tests.cpp -o $@

$(BUILD_DIR)/renderer_vk_test: $(VK_SRCS) engine/vr_core/pose_predictor.cpp tests/renderer_vk_test.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(VK_SRCS) engine/vr_core/pose_predictor.cpp tests/renderer_vk_test.cpp -ldl -o $@

$(BUILD_DIR)/prime_bridge_test: $(BRIDGE_SRCS) engine/vr_core/pose_predictor.cpp engine/hd_assets/material_registry.cpp tests/prime_bridge_test.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(BRIDGE_SRCS) engine/vr_core/pose_predictor.cpp engine/hd_assets/material_registry.cpp tests/prime_bridge_test.cpp -o $@

$(BUILD_DIR)/quest_client_test: $(QUEST_SRCS) engine/stream_protocol/packetizer.cpp engine/stream_protocol/udp_transport.cpp quest_client/tests/quest_client_test.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -Iquest_client/src $(QUEST_SRCS) engine/stream_protocol/packetizer.cpp engine/stream_protocol/udp_transport.cpp quest_client/tests/quest_client_test.cpp -o $@

$(BUILD_DIR)/hmd_backends_test: $(HMD_SRCS) tests/hmd_backends_test.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(HMD_SRCS) tests/hmd_backends_test.cpp -ldl -o $@

$(BUILD_DIR)/game_loop_test: $(ALL_ENGINE_SRCS) tests/game_loop_test.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -pthread $(ALL_ENGINE_SRCS) tests/game_loop_test.cpp -ldl -o $@

$(BUILD_DIR)/latency_and_launcher_test: $(ALL_ENGINE_SRCS) tests/latency_and_launcher_test.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -pthread $(ALL_ENGINE_SRCS) tests/latency_and_launcher_test.cpp -ldl -o $@

$(BUILD_DIR)/prime_disc_smoke_test: $(ALL_ENGINE_SRCS) tests/prime_disc_smoke_test.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -pthread $(ALL_ENGINE_SRCS) tests/prime_disc_smoke_test.cpp -ldl -o $@

$(BUILD_DIR)/oot_smoke_test: $(ALL_ENGINE_SRCS) tests/oot_smoke_test.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -pthread $(ALL_ENGINE_SRCS) tests/oot_smoke_test.cpp -ldl -o $@

$(BUILD_DIR)/stereo_smoke_demo: $(ALL_ENGINE_SRCS) tools/stereo_smoke_demo.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -pthread $(ALL_ENGINE_SRCS) tools/stereo_smoke_demo.cpp -ldl -o $@

$(BUILD_DIR)/vr_launcher: $(ALL_ENGINE_SRCS) tools/vr_launcher.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -pthread $(ALL_ENGINE_SRCS) tools/vr_launcher.cpp -ldl -o $@

$(BUILD_DIR)/stream_bench: $(CORE_SRCS) tools/stream_bench.cpp
	@mkdir -p $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -pthread $(CORE_SRCS) tools/stream_bench.cpp -o $@

test: $(BUILD_DIR)/engine_tests $(BUILD_DIR)/renderer_vk_test $(BUILD_DIR)/prime_bridge_test $(BUILD_DIR)/quest_client_test $(BUILD_DIR)/hmd_backends_test $(BUILD_DIR)/game_loop_test $(BUILD_DIR)/latency_and_launcher_test $(BUILD_DIR)/prime_disc_smoke_test $(BUILD_DIR)/oot_smoke_test $(BUILD_DIR)/vr_launcher
	./$(BUILD_DIR)/engine_tests
	./$(BUILD_DIR)/renderer_vk_test
	./$(BUILD_DIR)/prime_bridge_test
	./$(BUILD_DIR)/quest_client_test
	./$(BUILD_DIR)/hmd_backends_test
	./$(BUILD_DIR)/game_loop_test
	./$(BUILD_DIR)/latency_and_launcher_test
	./$(BUILD_DIR)/prime_disc_smoke_test
	./$(BUILD_DIR)/oot_smoke_test
	./$(BUILD_DIR)/vr_launcher --game oot --hmd index --demo-frames 5
	./$(BUILD_DIR)/vr_launcher --game prime --hmd vive --demo-frames 5

bench: $(BUILD_DIR)/stream_bench
	./$(BUILD_DIR)/stream_bench

clean:
	rm -rf $(BUILD_DIR)
