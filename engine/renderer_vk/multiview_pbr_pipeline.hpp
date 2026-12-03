#pragma once

#include "../vr_core/pose_predictor.hpp"

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace primevr::vk {

// std140-aligned single-pass stereo camera uniform buffer for VK_KHR_multiview.
// Matches StereoCameraUBO in shaders/prime_multiview_pbr.{vert,frag}.
struct alignas(16) StereoCameraUBO {
    std::array<Mat4, 2> view{};
    std::array<Mat4, 2> proj{};
    std::array<Mat4, 2> view_proj{};
    std::array<std::array<float, 4>, 2> eye_world_pos{};
    // x: left eye center U, y: right eye center U, z: inner sweet-spot radius, w: outer radius
    std::array<float, 4> foveation_params{0.25f, 0.75f, 0.14f, 0.48f};
    // x: time_sec, y: near_z, z: far_z, w: low 24 bits of pose_id
    std::array<float, 4> frame_params{0.0f, 0.1f, 1000.0f, 0.0f};
};

static_assert(sizeof(StereoCameraUBO) == 448,
              "StereoCameraUBO must match GLSL std140 layout (448 bytes)");
static_assert(alignof(StereoCameraUBO) == 16, "StereoCameraUBO must be 16-byte aligned");

// Column-major 4x4 matrix multiplication (a * b).
Mat4 MultiplyMat4(const Mat4& a, const Mat4& b) noexcept;

// Builds a rigid-body view matrix (inverse of eye world transform) from a 6DoF pose.
Mat4 BuildViewMatrixFromPose(const Pose6DoF& eye_pose) noexcept;

// Populates a StereoCameraUBO using reverse-Z asymmetric projections for both eyes.
StereoCameraUBO BuildStereoCameraUBO(const Pose6DoF& left_eye_pose,
                                     const Pose6DoF& right_eye_pose,
                                     const EyeFov& left_fov,
                                     const EyeFov& right_fov,
                                     float near_z,
                                     float far_z,
                                     float time_sec = 0.0f) noexcept;

// ---------------------------------------------------------------------------
// Hardware Foveated Encoding Quantization Map (VK_KHR_video_encode_quantization_map)
// ---------------------------------------------------------------------------

struct FoveatedQpMapConfig {
    uint32_t frame_width = 4128;        // Side-by-side Quest 3 stereo (2064 * 2)
    uint32_t frame_height = 2208;       // Quest 3 vertical resolution
    uint32_t block_size = 16;           // Quantization map texel size (16 for HEVC, 16/64 for AV1)
    bool side_by_side_stereo = true;    // Dual pancake-lens sweet spots at left/right halves
    float left_eye_center_u = 0.25f;    // Normalized [0, 1] across full frame width
    float left_eye_center_v = 0.50f;    // Normalized [0, 1] across full frame height
    float right_eye_center_u = 0.75f;
    float right_eye_center_v = 0.50f;
    float inner_radius = 0.18f;         // Normalized to eye height; inside -> min_qp_delta
    float outer_radius = 0.55f;         // Normalized to eye height; outside -> max_qp_delta
    int8_t min_qp_delta = -4;           // Sharper allocation in pancake-lens sweet spot
    int8_t max_qp_delta = 14;           // Higher compression at peripheral edges
};

struct FoveatedQpMap {
    uint32_t map_width = 0;
    uint32_t map_height = 0;
    uint32_t block_size = 16;
    // Row-major int8_t QP deltas directly uploadable to VK_FORMAT_R8_SINT image.
    std::vector<int8_t> qp_deltas;

    int8_t At(uint32_t x, uint32_t y) const noexcept {
        return qp_deltas[static_cast<size_t>(y) * map_width + x];
    }
};

// Generates a 2D QP delta map matching Quest 3 pancake-lens optics for
// VK_KHR_video_encode_quantization_map.
FoveatedQpMap GenerateFoveatedQpMap(const FoveatedQpMapConfig& cfg);

// ---------------------------------------------------------------------------
// Cyclic Intra-Refresh Planner (VK_KHR_video_encode_intra_refresh)
// ---------------------------------------------------------------------------

enum class IntraRefreshAxis : uint8_t {
    Columns = 0, // Vertical strips sweeping left -> right
    Rows = 1,    // Horizontal strips sweeping top -> bottom
};

struct IntraRefreshConfig {
    uint32_t frame_width = 4128;
    uint32_t frame_height = 2208;
    uint32_t block_size = 16;
    uint32_t cycle_duration_frames = 30; // Full-frame refresh every 30 frames (0.33s @ 90 Hz)
    IntraRefreshAxis axis = IntraRefreshAxis::Columns;
};

struct IntraRefreshRegion {
    uint32_t cycle_index = 0;      // [0, cycle_duration - 1]
    uint32_t cycle_duration = 1;
    uint32_t start_block = 0;      // First CTU/superblock index along refresh axis
    uint32_t block_count = 0;      // Number of CTU/superblocks refreshed on this frame
    uint32_t offset_px = 0;        // Pixel offset along refresh axis
    uint32_t extent_px = 0;        // Pixel extent along refresh axis
    uint32_t cross_extent_px = 0;  // Full frame extent perpendicular to refresh axis
    bool is_cycle_start = false;
    bool is_cycle_end = false;
};

// Schedules per-frame intra-refresh slices across a fixed cycle duration so
// Wi-Fi 5 wireless streaming never experiences IDR keyframe bitrate spikes.
class CyclicIntraRefreshPlanner {
public:
    explicit CyclicIntraRefreshPlanner(const IntraRefreshConfig& cfg) noexcept;

    IntraRefreshRegion ComputeFrameRegion(uint64_t frame_index) const noexcept;

    uint32_t TotalBlocks() const noexcept { return total_blocks_; }
    uint32_t CycleDuration() const noexcept { return cycle_duration_; }
    uint32_t BlockSize() const noexcept { return block_size_; }
    IntraRefreshAxis Axis() const noexcept { return axis_; }

private:
    uint32_t frame_width_ = 0;
    uint32_t frame_height_ = 0;
    uint32_t block_size_ = 16;
    uint32_t total_blocks_ = 1;
    uint32_t cycle_duration_ = 1;
    IntraRefreshAxis axis_ = IntraRefreshAxis::Columns;
};

// Built-in GLSL 4.60 GL_EXT_multiview TEV+PBR shader sources (mirrored in shaders/).
std::string_view GetMultiviewVertexShaderGlsl() noexcept;
std::string_view GetMultiviewFragmentShaderGlsl() noexcept;

} // namespace primevr::vk
