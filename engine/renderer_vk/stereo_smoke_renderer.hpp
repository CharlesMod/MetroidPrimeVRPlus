#pragma once

#include "../prime_bridge/prime_vr_bridge.hpp"
#include "multiview_pbr_pipeline.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace primevr::vk {

// Configuration for the cross-platform C++20 side-by-side 3D stereo PBR smoke renderer.
struct StereoSmokeConfig {
    uint32_t eye_width = 1024;
    uint32_t eye_height = 1024;
    float ipd_meters = 0.063f;     // Interpupillary distance in meters (Quest 3 default: 63 mm)
    float cant_angle_deg = 0.0f;   // Optional outward eye canting (e.g. 5.0 deg for Valve Index)
    float near_z = 0.1f;
    float far_z = 100.0f;
    // Asymmetric VR eye FOVs (radians); defaults match a wide Quest-class optic.
    EyeFov left_fov{-0.90f, 0.78f, 0.84f, -0.84f};
    EyeFov right_fov{-0.78f, 0.90f, 0.84f, -0.84f};
    uint32_t worker_threads = 0;   // 0 = auto-detect (clamped to [1, 8])
};

// Rendered side-by-side stereo frame (Left eye in [0, eye_width), Right eye in [eye_width, width)).
struct StereoSmokeFrame {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t eye_width = 0;
    uint32_t eye_height = 0;
    std::vector<uint8_t> rgb24;    // Tightly packed RGB24 (width * height * 3 bytes)
    StereoCameraUBO camera_ubo{};  // Exact reverse-Z StereoCameraUBO used for this frame
    bridge::StereoEyeOutput eye_output{};
    double render_time_ms = 0.0;
    double mean_eye_disparity = 0.0; // Mean absolute channel delta between Left & Right halves
};

// Cross-platform C++20 offscreen stereo PBR smoke renderer.
// Uses PrimeVrBridge + StereoCameraUBO reverse-Z asymmetric projection math to render an
// animated Chozo-style PBR test room with normal-mapped stone/bronze materials, emissive
// energy conduits, rotating Chozo artifact cubes, and authentic stereo parallax.
class StereoSmokeRenderer {
public:
    explicit StereoSmokeRenderer(const StereoSmokeConfig& config = {}) noexcept;

    const StereoSmokeConfig& Config() const noexcept { return config_; }
    void SetConfig(const StereoSmokeConfig& config) noexcept { config_ = config; }

    // Renders a full side-by-side RGB24 stereo frame at animation timestamp `time_sec`.
    StereoSmokeFrame RenderFrame(float time_sec, uint64_t pose_id = 1) const;

    // Reuses `out_frame.rgb24` storage to avoid per-frame allocations in multi-frame loops.
    void RenderFrameInto(float time_sec, uint64_t pose_id, StereoSmokeFrame& out_frame) const;

    // Writes a binary P6 PPM image for quick inspection or ffmpeg PNG conversion.
    static bool WritePpm(const StereoSmokeFrame& frame, const std::string& path);

private:
    StereoSmokeConfig config_{};
};

} // namespace primevr::vk
