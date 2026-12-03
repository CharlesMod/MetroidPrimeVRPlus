#pragma once

#include "../vr_core/hmd_backend.hpp"

#include <cstdint>
#include <vector>

namespace primevr::hmd {

struct DistortionVertex {
    float ndc_x = 0.0f;
    float ndc_y = 0.0f;
    float uv_r[2]{0.0f, 0.0f};
    float uv_g[2]{0.0f, 0.0f};
    float uv_b[2]{0.0f, 0.0f};
};

struct DistortionMesh {
    std::vector<DistortionVertex> vertices;
    std::vector<uint32_t> indices;
    uint32_t grid_cols = 0;
    uint32_t grid_rows = 0;
};

// Generates a per-eye triangle mesh with separate R/G/B radial distortion UVs
// for direct-to-panel scanout on Valve Index and HTC Vive (eliminating SteamVR
// compositor overhead on Linux DRM direct-mode displays).
DistortionMesh GenerateLensDistortionMesh(const LensDistortionParams& params,
                                          uint32_t grid_cols = 48,
                                          uint32_t grid_rows = 48);

// Applies outward horizontal display canting (e.g. Valve Index +/-5 degrees)
// to the head orientation in VR tracking space (+Y up, -Z forward).
// eye_index: 0 = left (+cant_deg yaw), 1 = right (-cant_deg yaw).
Quat ComputeCantedEyeOrientation(const Quat& head_orientation,
                                 int eye_index,
                                 float cant_angle_deg) noexcept;

// Normalizes HTC Vive Wand circular trackpad input or Valve Index Knuckles
// grip force into unified Metroid Prime movement/action values.
void NormalizeControllerInputs(ControllerState& ctrl, float deadzone = 0.12f) noexcept;

} // namespace primevr::hmd
