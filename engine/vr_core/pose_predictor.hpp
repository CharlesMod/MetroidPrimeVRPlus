#pragma once

#include "vr_math.hpp"

#include <cstdint>

namespace primevr {

struct Pose6DoF {
    Vec3 position{};
    Quat orientation = Quat::Identity();
    Vec3 linear_velocity{};   // meters / sec in VR tracking space
    Vec3 angular_velocity{};  // radians / sec (axis * speed) in VR tracking space
    uint64_t timestamp_ns = 0;
    uint64_t pose_id = 0;
    bool valid = false;
};

struct EyeFov {
    float angle_left = -0.85f;   // radians (negative)
    float angle_right = 0.85f;   // radians (positive)
    float angle_up = 0.85f;      // radians (positive)
    float angle_down = -0.85f;   // radians (negative)
};

// Predicts a 6DoF pose forward to target_time_ns using kinematic extrapolation,
// clamped to max_prediction_sec to prevent overshoot on packet hiccups.
Pose6DoF PredictPose(const Pose6DoF& measured,
                     uint64_t target_time_ns,
                     float max_prediction_sec = 0.050f) noexcept;

// Builds a Vulkan-clip-space (Z in [0, 1], Y-down flipped for Vulkan) asymmetric
// perspective matrix. Uses reverse-Z (near -> 1, far -> 0) for superior VR depth precision.
Mat4 BuildReverseZAsymmetricProjection(const EyeFov& fov, float near_z, float far_z) noexcept;

// Computes widened symmetric culling tangents covering both eyes' asymmetric FOVs
// so Retro's aggressive room/portal culling never pops geometry in peripheral VR vision.
struct CullingTangents {
    float tan_half_width = 1.0f;
    float tan_half_height = 1.0f;
};
CullingTangents ComputeCombinedCullingTangents(const EyeFov& left_eye,
                                               const EyeFov& right_eye,
                                               float margin_scale = 1.05f) noexcept;

// Exponentially smoothed 6DoF arm cannon tracker with tracking-glitch snap recovery.
class CannonSmoother {
public:
    explicit CannonSmoother(float keep_ratio = 0.24f, float snap_distance_m = 2.0f) noexcept
        : keep_ratio_(keep_ratio), snap_distance_m_(snap_distance_m) {}

    void Reset() noexcept { initialized_ = false; }

    Pose6DoF Update(const Pose6DoF& raw_controller) noexcept;

private:
    float keep_ratio_;
    float snap_distance_m_;
    bool initialized_ = false;
    Pose6DoF smoothed_{};
};

} // namespace primevr
