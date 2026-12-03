#include "../engine/renderer_vk/multiview_pbr_pipeline.hpp"
#include "../engine/renderer_vk/vk_dynamic_loader.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

namespace {

bool Near(float a, float b, float eps = 1e-4f) {
    return std::fabs(a - b) <= eps;
}

void TestStereoCameraUBO() {
    using namespace primevr;
    using namespace primevr::vk;

    Pose6DoF left_pose{};
    left_pose.position = {-0.032f, 1.65f, 0.0f};
    left_pose.orientation = Quat::Identity();
    left_pose.pose_id = 12345;
    left_pose.valid = true;

    Pose6DoF right_pose = left_pose;
    right_pose.position.x = 0.032f;

    const EyeFov left_fov{-0.95f, 0.78f, 0.85f, -0.88f};
    const EyeFov right_fov{-0.78f, 0.95f, 0.85f, -0.88f};

    const StereoCameraUBO ubo =
        BuildStereoCameraUBO(left_pose, right_pose, left_fov, right_fov, 0.1f, 1000.0f, 1.5f);

    assert(Near(ubo.eye_world_pos[0][0], -0.032f));
    assert(Near(ubo.eye_world_pos[1][0], 0.032f));
    assert(Near(ubo.frame_params[0], 1.5f));
    assert(Near(ubo.frame_params[1], 0.1f));
    assert(Near(ubo.frame_params[2], 1000.0f));
    assert(Near(ubo.frame_params[3], 12345.0f));

    // Vulkan Y-flip and reverse-Z perspective check
    assert(ubo.proj[0].At(1, 1) < 0.0f);
    assert(ubo.proj[1].At(1, 1) < 0.0f);
    assert(Near(ubo.proj[0].At(2, 3), -1.0f));

    // View translation should negate eye position for identity orientation
    assert(Near(ubo.view[0].At(3, 0), 0.032f));
    assert(Near(ubo.view[1].At(3, 0), -0.032f));
    assert(Near(ubo.view[0].At(3, 1), -1.65f));

    // Shaders must declare GL_EXT_multiview and reference gl_ViewIndex
    const auto vert = GetMultiviewVertexShaderGlsl();
    const auto frag = GetMultiviewFragmentShaderGlsl();
    assert(vert.find("GL_EXT_multiview") != std::string_view::npos);
    assert(vert.find("gl_ViewIndex") != std::string_view::npos);
    assert(frag.find("GL_EXT_multiview") != std::string_view::npos);
    assert(frag.find("u_orm_map") != std::string_view::npos);
}

void TestFoveatedQpMap() {
    using namespace primevr::vk;

    FoveatedQpMapConfig cfg{};
    cfg.frame_width = 4128;
    cfg.frame_height = 2208;
    cfg.block_size = 16;
    cfg.side_by_side_stereo = true;
    cfg.min_qp_delta = -4;
    cfg.max_qp_delta = 14;

    const FoveatedQpMap map = GenerateFoveatedQpMap(cfg);
    assert(map.map_width == 258);
    assert(map.map_height == 138);
    assert(map.qp_deltas.size() == static_cast<size_t>(258) * 138);

    const uint32_t cy = map.map_height / 2;
    const uint32_t left_cx = map.map_width / 4;
    const uint32_t right_cx = (map.map_width * 3) / 4;

    // Both eye centers must sit inside the pancake-lens sweet spot (min_qp_delta)
    assert(map.At(left_cx, cy) == cfg.min_qp_delta);
    assert(map.At(right_cx, cy) == cfg.min_qp_delta);

    // Outer periphery corners must reach high compression (max_qp_delta)
    assert(map.At(0, 0) == cfg.max_qp_delta);
    assert(map.At(map.map_width - 1, 0) == cfg.max_qp_delta);
    assert(map.At(0, map.map_height - 1) == cfg.max_qp_delta);
    assert(map.At(map.map_width - 1, map.map_height - 1) == cfg.max_qp_delta);

    // Monotonic radial falloff from left eye center toward top edge
    int8_t prev = map.At(left_cx, cy);
    for (uint32_t dy = 1; dy <= cy; ++dy) {
        const int8_t cur = map.At(left_cx, cy - dy);
        assert(cur >= prev);
        prev = cur;
    }

    // All values stay strictly within [min_qp_delta, max_qp_delta]
    for (int8_t qp : map.qp_deltas) {
        assert(qp >= cfg.min_qp_delta && qp <= cfg.max_qp_delta);
    }

    // Mono mode sanity check
    FoveatedQpMapConfig mono_cfg = cfg;
    mono_cfg.frame_width = 2064;
    mono_cfg.side_by_side_stereo = false;
    const FoveatedQpMap mono = GenerateFoveatedQpMap(mono_cfg);
    assert(mono.At(mono.map_width / 2, mono.map_height / 2) == mono_cfg.min_qp_delta);
    assert(mono.At(0, 0) == mono_cfg.max_qp_delta);
}

void TestCyclicIntraRefreshPlanner() {
    using namespace primevr::vk;

    // Test column-wise cyclic intra-refresh over 30 frames (90 Hz -> 3 Hz full refresh)
    {
        IntraRefreshConfig cfg{};
        cfg.frame_width = 4128;
        cfg.frame_height = 2208;
        cfg.block_size = 16;
        cfg.cycle_duration_frames = 30;
        cfg.axis = IntraRefreshAxis::Columns;

        CyclicIntraRefreshPlanner planner(cfg);
        assert(planner.TotalBlocks() == 258);
        assert(planner.CycleDuration() == 30);

        uint32_t expected_start = 0;
        uint32_t total_blocks_covered = 0;
        uint32_t total_px_covered = 0;

        for (uint64_t f = 0; f < 30; ++f) {
            const IntraRefreshRegion r = planner.ComputeFrameRegion(f);
            assert(r.cycle_index == f);
            assert(r.cycle_duration == 30);
            assert(r.is_cycle_start == (f == 0));
            assert(r.is_cycle_end == (f == 29));
            assert(r.start_block == expected_start);
            assert(r.block_count > 0);
            assert(r.cross_extent_px == 2208);

            expected_start += r.block_count;
            total_blocks_covered += r.block_count;
            total_px_covered += r.extent_px;
        }

        assert(total_blocks_covered == 258);
        assert(total_px_covered == 4128);

        // Wrap-around check
        const IntraRefreshRegion r0 = planner.ComputeFrameRegion(0);
        const IntraRefreshRegion r30 = planner.ComputeFrameRegion(30);
        assert(r0.start_block == r30.start_block && r0.block_count == r30.block_count &&
               r0.offset_px == r30.offset_px && r0.extent_px == r30.extent_px);
    }

    // Test row-wise cyclic intra-refresh with non-multiple height
    {
        IntraRefreshConfig cfg{};
        cfg.frame_width = 1920;
        cfg.frame_height = 1080;
        cfg.block_size = 64; // AV1 superblock size
        cfg.cycle_duration_frames = 10;
        cfg.axis = IntraRefreshAxis::Rows;

        CyclicIntraRefreshPlanner planner(cfg);
        assert(planner.TotalBlocks() == 17); // ceil(1080 / 64) = 17

        uint32_t total_px = 0;
        uint32_t total_blocks = 0;
        for (uint64_t f = 0; f < 10; ++f) {
            const IntraRefreshRegion r = planner.ComputeFrameRegion(f);
            assert(r.cross_extent_px == 1920);
            total_px += r.extent_px;
            total_blocks += r.block_count;
        }
        assert(total_blocks == 17);
        assert(total_px == 1080);
    }
}

void TestDynamicVulkanLoader() {
    using namespace primevr::vk;

    VulkanContext ctx;
    std::string err;
    const bool ok = ctx.Initialize("PrimeVR Renderer Test", &err);
    if (!ok) {
        std::cerr << "[WARN] Vulkan initialization unavailable in this environment: " << err
                  << "\n";
        assert(false && "VulkanContext::Initialize failed");
        return;
    }

    std::cout << "Vulkan Loader API Version: "
              << VulkanContext::FormatApiVersion(ctx.InstanceApiVersion()) << "\n";
    std::cout << "Enumerated GPUs (" << ctx.EnumeratedGpus().size() << "):\n";
    for (const auto& gpu : ctx.EnumeratedGpus()) {
        std::cout << "  - " << gpu.device_name << " ["
                  << VulkanContext::DeviceTypeName(gpu.device_type) << ", Vulkan "
                  << VulkanContext::FormatApiVersion(gpu.api_version) << ", gfxQF="
                  << gpu.graphics_queue_family << ", encQF="
                  << (gpu.video_encode_queue_family == kVkQueueFamilyIgnored
                          ? std::string("none")
                          : std::to_string(gpu.video_encode_queue_family))
                  << "]\n";
    }

    const auto& gpu = ctx.SelectedGpu();
    std::cout << "Selected GPU: " << gpu.device_name << " ("
              << VulkanContext::DeviceTypeName(gpu.device_type) << ")\n";
    std::cout << "Enabled Device Extensions (" << ctx.EnabledDeviceExtensions().size() << "):\n";
    for (const auto& ext : ctx.EnabledDeviceExtensions()) {
        std::cout << "  * " << ext << "\n";
    }

    assert(ctx.IsInitialized());
    assert(ctx.Instance() != nullptr);
    assert(ctx.PhysicalDevice() != nullptr);
    assert(ctx.Device() != nullptr);
    assert(ctx.GraphicsQueue() != nullptr);
    assert(ctx.GetDeviceProcAddr("vkQueueSubmit") != nullptr);

    if (gpu.device_type == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
        // On the RTX 5080 host, verify all PrimeVR streaming & multiview capabilities are live!
        assert(gpu.graphics_queue_family != kVkQueueFamilyIgnored);
        assert(gpu.video_encode_queue_family != kVkQueueFamilyIgnored);
        assert(ctx.VideoEncodeQueue() != nullptr);

        assert(gpu.extensions.multiview);
        assert(gpu.extensions.fragment_shading_rate);
        assert(gpu.extensions.video_encode_queue);
        assert(gpu.extensions.video_encode_av1);
        assert(gpu.extensions.video_encode_h265);
        assert(gpu.extensions.video_encode_intra_refresh);
        assert(gpu.extensions.video_encode_quantization_map);
        assert(gpu.extensions.external_memory_dma_buf);
    } else {
        std::cout << "[INFO] Discrete GPU not exposed in current sandbox; ran against "
                  << gpu.device_name << "\n";
    }

    ctx.Shutdown();
    assert(!ctx.IsInitialized());
}

} // namespace

int main() {
    TestStereoCameraUBO();
    TestFoveatedQpMap();
    TestCyclicIntraRefreshPlanner();
    TestDynamicVulkanLoader();

    std::cout << "[PASS] All PrimeVR renderer_vk tests passed!\n";
    return 0;
}
