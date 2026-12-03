#include "pose_predictor.hpp"

#include <algorithm>
#include <cmath>

namespace primevr {

Pose6DoF PredictPose(const Pose6DoF& measured,
                     uint64_t target_time_ns,
                     float max_prediction_sec) noexcept {
    if (!measured.valid || target_time_ns <= measured.timestamp_ns) {
        return measured;
    }

    const double raw_dt = static_cast<double>(target_time_ns - measured.timestamp_ns) * 1e-9;
    const float dt = static_cast<float>(std::min(raw_dt, static_cast<double>(max_prediction_sec)));

    Pose6DoF out = measured;
    out.timestamp_ns = target_time_ns;

    // Linear extrapolation
    out.position = measured.position + measured.linear_velocity * dt;

    // Angular extrapolation: integrate angular velocity vector over dt
    const float omega_speed = measured.angular_velocity.Length();
    if (omega_speed > 1e-6f) {
        const Quat delta_q = Quat::FromAxisAngle(measured.angular_velocity, omega_speed * dt);
        out.orientation = (delta_q * measured.orientation).Normalized();
    }

    return out;
}

Mat4 BuildReverseZAsymmetricProjection(const EyeFov& fov, float near_z, float far_z) noexcept {
    const float tan_l = std::tan(fov.angle_left);
    const float tan_r = std::tan(fov.angle_right);
    const float tan_u = std::tan(fov.angle_up);
    const float tan_d = std::tan(fov.angle_down);

    const float tan_w = tan_r - tan_l;
    const float tan_h = tan_u - tan_d;

    Mat4 p{};
    p.m.fill(0.0f);

    // Vulkan NDC: X in [-1, 1], Y in [-1, 1] (top = -1), Z in [1 (near), 0 (far)]
    p.At(0, 0) = 2.0f / tan_w;
    p.At(1, 1) = -2.0f / tan_h; // Vulkan Y-flip
    p.At(2, 0) = (tan_r + tan_l) / tan_w;
    p.At(2, 1) = -(tan_u + tan_d) / tan_h;
    p.At(2, 2) = near_z / (far_z - near_z);
    p.At(2, 3) = -1.0f;
    p.At(3, 2) = (far_z * near_z) / (far_z - near_z);

    return p;
}

CullingTangents ComputeCombinedCullingTangents(const EyeFov& left_eye,
                                               const EyeFov& right_eye,
                                               float margin_scale) noexcept {
    constexpr float kMaxAngle = 85.0f * kDegToRad;
    auto safe_tan = [kMaxAngle](float rad) -> float {
        return std::tan(std::min(std::fabs(rad), kMaxAngle));
    };

    const float w = std::max({
        safe_tan(left_eye.angle_left),
        safe_tan(left_eye.angle_right),
        safe_tan(right_eye.angle_left),
        safe_tan(right_eye.angle_right),
    });
    const float h = std::max({
        safe_tan(left_eye.angle_up),
        safe_tan(left_eye.angle_down),
        safe_tan(right_eye.angle_up),
        safe_tan(right_eye.angle_down),
    });

    return {w * margin_scale, h * margin_scale};
}

Pose6DoF CannonSmoother::Update(const Pose6DoF& raw_controller) noexcept {
    if (!raw_controller.valid) {
        return smoothed_;
    }
    if (!initialized_) {
        smoothed_ = raw_controller;
        initialized_ = true;
        return smoothed_;
    }

    const float dist = (raw_controller.position - smoothed_.position).Length();
    if (dist > snap_distance_m_) {
        smoothed_ = raw_controller;
        return smoothed_;
    }

    const float t = 1.0f - keep_ratio_;
    smoothed_.position = smoothed_.position * keep_ratio_ + raw_controller.position * t;
    smoothed_.orientation = Quat::Nlerp(smoothed_.orientation, raw_controller.orientation, t);
    smoothed_.linear_velocity = raw_controller.linear_velocity;
    smoothed_.angular_velocity = raw_controller.angular_velocity;
    smoothed_.timestamp_ns = raw_controller.timestamp_ns;
    smoothed_.pose_id = raw_controller.pose_id;
    smoothed_.valid = true;
    return smoothed_;
}

} // namespace primevr
