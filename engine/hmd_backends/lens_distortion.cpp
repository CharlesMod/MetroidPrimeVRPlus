#include "lens_distortion.hpp"

#include <algorithm>
#include <cmath>

namespace primevr::hmd {
namespace {

inline float EvalRadialScale(float r2, float k1, float k2) noexcept {
    return 1.0f + k1 * r2 + k2 * r2 * r2;
}

} // namespace

DistortionMesh GenerateLensDistortionMesh(const LensDistortionParams& params,
                                          uint32_t grid_cols,
                                          uint32_t grid_rows) {
    DistortionMesh mesh{};
    mesh.grid_cols = std::max<uint32_t>(grid_cols, 2);
    mesh.grid_rows = std::max<uint32_t>(grid_rows, 2);

    const uint32_t vx_count = mesh.grid_cols + 1;
    const uint32_t vy_count = mesh.grid_rows + 1;
    mesh.vertices.reserve(static_cast<size_t>(vx_count) * vy_count);

    for (uint32_t y = 0; y < vy_count; ++y) {
        const float v = static_cast<float>(y) / static_cast<float>(mesh.grid_rows);
        const float dv = v - params.optical_center_v;
        for (uint32_t x = 0; x < vx_count; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(mesh.grid_cols);
            const float du = u - params.optical_center_u;
            const float r2 = du * du + dv * dv;

            const float sr = EvalRadialScale(r2, params.k1_r, params.k2_r);
            const float sg = EvalRadialScale(r2, params.k1_g, params.k2_g);
            const float sb = EvalRadialScale(r2, params.k1_b, params.k2_b);

            DistortionVertex vtx{};
            vtx.ndc_x = u * 2.0f - 1.0f;
            vtx.ndc_y = v * 2.0f - 1.0f;
            vtx.uv_r[0] = params.optical_center_u + du * sr;
            vtx.uv_r[1] = params.optical_center_v + dv * sr;
            vtx.uv_g[0] = params.optical_center_u + du * sg;
            vtx.uv_g[1] = params.optical_center_v + dv * sg;
            vtx.uv_b[0] = params.optical_center_u + du * sb;
            vtx.uv_b[1] = params.optical_center_v + dv * sb;
            mesh.vertices.push_back(vtx);
        }
    }

    mesh.indices.reserve(static_cast<size_t>(mesh.grid_cols) * mesh.grid_rows * 6);
    for (uint32_t y = 0; y < mesh.grid_rows; ++y) {
        for (uint32_t x = 0; x < mesh.grid_cols; ++x) {
            const uint32_t i0 = y * vx_count + x;
            const uint32_t i1 = i0 + 1;
            const uint32_t i2 = i0 + vx_count;
            const uint32_t i3 = i2 + 1;

            mesh.indices.push_back(i0);
            mesh.indices.push_back(i2);
            mesh.indices.push_back(i1);

            mesh.indices.push_back(i1);
            mesh.indices.push_back(i2);
            mesh.indices.push_back(i3);
        }
    }

    return mesh;
}

Quat ComputeCantedEyeOrientation(const Quat& head_orientation,
                                 int eye_index,
                                 float cant_angle_deg) noexcept {
    if (std::fabs(cant_angle_deg) <= 1e-5f) {
        return head_orientation.Normalized();
    }
    // Left eye (0) cants outward left (+Y yaw), right eye (1) cants outward right (-Y yaw).
    const float sign = (eye_index == 0) ? 1.0f : -1.0f;
    const Quat cant_q = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, sign * cant_angle_deg * kDegToRad);
    return (head_orientation * cant_q).Normalized();
}

void NormalizeControllerInputs(ControllerState& ctrl, float deadzone) noexcept {
    const float mag = std::sqrt(ctrl.stick_x * ctrl.stick_x + ctrl.stick_y * ctrl.stick_y);
    if (mag < deadzone) {
        ctrl.stick_x = 0.0f;
        ctrl.stick_y = 0.0f;
    } else if (mag > 1.0f) {
        ctrl.stick_x /= mag;
        ctrl.stick_y /= mag;
    } else {
        const float scaled = (mag - deadzone) / (1.0f - deadzone);
        const float ratio = scaled / mag;
        ctrl.stick_x *= ratio;
        ctrl.stick_y *= ratio;
    }

    if (ctrl.type == ControllerType::ValveIndexKnuckles) {
        // Combine capacitive finger curl + squeeze force into a crisp analog grip value.
        const float curl_avg =
            (ctrl.finger_curl[2] + ctrl.finger_curl[3] + ctrl.finger_curl[4]) / 3.0f;
        ctrl.grip = std::clamp(std::max(ctrl.grip_force, curl_avg), 0.0f, 1.0f);
    }
}

} // namespace primevr::hmd
