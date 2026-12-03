#include "prime_vr_bridge.hpp"

#include <algorithm>
#include <cmath>

namespace primevr::bridge {
namespace {

float Dot(const Vec3& a, const Vec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 Cross(const Vec3& a, const Vec3& b) noexcept {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

Vec3 NormalizeOr(const Vec3& v, const Vec3& fallback) noexcept {
    const float len = v.Length();
    if (len <= 1e-6f) {
        return fallback;
    }
    const float inv = 1.0f / len;
    return {v.x * inv, v.y * inv, v.z * inv};
}

float WrapAnglePi(float rad) noexcept {
    while (rad > kPi) {
        rad -= 2.0f * kPi;
    }
    while (rad < -kPi) {
        rad += 2.0f * kPi;
    }
    return rad;
}

// Converts an orthonormal Prime basis (right=+X, forward=+Y, up=+Z) to a unit quaternion.
Quat QuatFromPrimeBasis(const Vec3& r, const Vec3& f, const Vec3& u) noexcept {
    const float m00 = r.x, m01 = f.x, m02 = u.x;
    const float m10 = r.y, m11 = f.y, m12 = u.y;
    const float m20 = r.z, m21 = f.z, m22 = u.z;

    const float tr = m00 + m11 + m22;
    Quat q{};
    if (tr > 0.0f) {
        const float s = 2.0f * std::sqrt(tr + 1.0f);
        q.w = 0.25f * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        const float s = 2.0f * std::sqrt(1.0f + m00 - m11 - m22);
        q.w = (m21 - m12) / s;
        q.x = 0.25f * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        const float s = 2.0f * std::sqrt(1.0f + m11 - m00 - m22);
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25f * s;
        q.z = (m12 + m21) / s;
    } else {
        const float s = 2.0f * std::sqrt(1.0f + m22 - m00 - m11);
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25f * s;
    }
    return q.Normalized();
}

float YawFromForwardPrime(const Vec3& fwd) noexcept {
    const float horiz_len_sq = fwd.x * fwd.x + fwd.y * fwd.y;
    if (horiz_len_sq <= 1e-8f) {
        return 0.0f;
    }
    // Prime forward for yaw psi about +Z is (-sin(psi), cos(psi), 0).
    return std::atan2(-fwd.x, fwd.y);
}

} // namespace

Mat4 PrimeTransform::ToMat4() const noexcept {
    const Vec3 r = Right();
    const Vec3 f = Forward();
    const Vec3 u = Up();

    Mat4 out{};
    out.At(0, 0) = r.x; out.At(1, 0) = f.x; out.At(2, 0) = u.x; out.At(3, 0) = position.x;
    out.At(0, 1) = r.y; out.At(1, 1) = f.y; out.At(2, 1) = u.y; out.At(3, 1) = position.y;
    out.At(0, 2) = r.z; out.At(1, 2) = f.z; out.At(2, 2) = u.z; out.At(3, 2) = position.z;
    out.At(0, 3) = 0.0f; out.At(1, 3) = 0.0f; out.At(2, 3) = 0.0f; out.At(3, 3) = 1.0f;
    return out;
}

Mat4 PrimeTransform::ToVulkanViewMat4() const noexcept {
    const Vec3 r = Right();
    const Vec3 f = Forward();
    const Vec3 u = Up();

    // Camera space: +X = right, +Y = up, -Z = forward (so +Z = -forward).
    Mat4 v{};
    v.At(0, 0) = r.x;  v.At(1, 0) = r.y;  v.At(2, 0) = r.z;  v.At(3, 0) = -Dot(r, position);
    v.At(0, 1) = u.x;  v.At(1, 1) = u.y;  v.At(2, 1) = u.z;  v.At(3, 1) = -Dot(u, position);
    v.At(0, 2) = -f.x; v.At(1, 2) = -f.y; v.At(2, 2) = -f.z; v.At(3, 2) = Dot(f, position);
    v.At(0, 3) = 0.0f; v.At(1, 3) = 0.0f; v.At(2, 3) = 0.0f; v.At(3, 3) = 1.0f;
    return v;
}

PrimeVrBridge::PrimeVrBridge(const PrimeVrBridgeConfig& config) noexcept
    : config_(config),
      cannon_smoother_(config.cannon_smooth_keep, config.cannon_snap_distance_m) {}

void PrimeVrBridge::SetConfig(const PrimeVrBridgeConfig& config) noexcept {
    const bool smoother_changed =
        (config.cannon_smooth_keep != config_.cannon_smooth_keep) ||
        (config.cannon_snap_distance_m != config_.cannon_snap_distance_m);
    config_ = config;
    if (smoother_changed) {
        cannon_smoother_ = CannonSmoother(config_.cannon_smooth_keep,
                                          config_.cannon_snap_distance_m);
    }
}

void PrimeVrBridge::UpdateTracking(const VrTrackingFrame& frame) noexcept {
    frame_ = frame;
}

void PrimeVrBridge::UpdateTrackingPredicted(const VrTrackingFrame& frame,
                                            uint64_t target_time_ns,
                                            float max_prediction_sec) noexcept {
    frame_ = frame;
    frame_.head = PredictPose(frame.head, target_time_ns, max_prediction_sec);
    frame_.left_controller = PredictPose(frame.left_controller, target_time_ns, max_prediction_sec);
    frame_.right_controller = PredictPose(frame.right_controller, target_time_ns, max_prediction_sec);
}

void PrimeVrBridge::SetRoomScaleConsumed(const Vec3& consumed_vr_meters) noexcept {
    room_scale_consumed_vr_ = consumed_vr_meters;
}

PrimeTransform PrimeVrBridge::ApplyRoomScaleCameraOffset(
    const PrimeTransform& camera_xf) const noexcept {
    if (!frame_.immersive || !frame_.base_valid) {
        return camera_xf;
    }
    const Quat lean_inv = Quat::FromAxisAngle({1.0f, 0.0f, 0.0f},
                                              -config_.lean_back_degrees * kDegToRad);
    const Vec3 offset_prime =
        lean_inv.Rotate(VrToPrimeVec(room_scale_consumed_vr_)) * config_.units_per_meter;
    PrimeTransform out = camera_xf;
    out.position = camera_xf.position - camera_xf.TransformVector(offset_prime);
    return out;
}

Quat PrimeVrBridge::ExtractBodyYaw(const PrimeTransform& camera_xf) const noexcept {
    const Vec3 fwd = camera_xf.Forward();
    return Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, YawFromForwardPrime(fwd));
}

Quat PrimeVrBridge::ComputeHeadLocalRotation() const noexcept {
    const Quat lean_inv = Quat::FromAxisAngle({1.0f, 0.0f, 0.0f},
                                              -config_.lean_back_degrees * kDegToRad);
    return (lean_inv * VrToPrimeQuat(frame_.head.orientation)).Normalized();
}

Vec3 PrimeVrBridge::ComputeTrackingBaseVr() const noexcept {
    if (frame_.base_valid) {
        return {
            frame_.tracking_base_position.x + room_scale_consumed_vr_.x,
            frame_.tracking_base_position.y,
            frame_.tracking_base_position.z + room_scale_consumed_vr_.z,
        };
    }
    if (frame_.head.valid) {
        return frame_.head.position;
    }
    return {};
}

Vec3 PrimeVrBridge::TrackingPointToWorld(const Vec3& vr_point,
                                         const Vec3& player_eye_world,
                                         const Quat& body_yaw) const noexcept {
    const Vec3 base = ComputeTrackingBaseVr();
    const Vec3 rel_vr = vr_point - base;
    const Vec3 rel_prime = VrToPrimeVec(rel_vr) * config_.units_per_meter;
    return player_eye_world + body_yaw.Rotate(rel_prime);
}

StereoEyeOutput PrimeVrBridge::ComputeStereoEyeTransforms(const PrimeTransform& body_camera_xf,
                                                          float near_z,
                                                          float far_z) const noexcept {
    StereoEyeOutput out{};
    if (!frame_.immersive || !frame_.head.valid) {
        return out;
    }

    const Quat lean_inv = Quat::FromAxisAngle({1.0f, 0.0f, 0.0f},
                                              -config_.lean_back_degrees * kDegToRad);
    const Quat head_local_rot = (lean_inv * VrToPrimeQuat(frame_.head.orientation)).Normalized();
    const Quat head_world_rot = (body_camera_xf.orientation * head_local_rot).Normalized();

    Vec3 head_offset_prime{};
    if (frame_.base_valid) {
        const Vec3 from_base_vr = frame_.head.position - frame_.tracking_base_position;
        head_offset_prime = lean_inv.Rotate(VrToPrimeVec(from_base_vr)) * config_.units_per_meter;
    }

    const Vec3 head_world_pos =
        body_camera_xf.position + body_camera_xf.TransformVector(head_offset_prime);

    out.head_world_transform = {head_world_pos, head_world_rot};

    const float half_ipd_prime = 0.5f * frame_.ipd_meters * config_.units_per_meter;
    const Vec3 head_right = head_world_rot.Rotate({1.0f, 0.0f, 0.0f});

    for (size_t i = 0; i < 2; ++i) {
        const float side = (i == 0) ? -1.0f : 1.0f; // 0 = Left (-X), 1 = Right (+X)
        PrimeTransform eye_xf{};
        eye_xf.position = head_world_pos + head_right * (side * half_ipd_prime);
        eye_xf.orientation = head_world_rot;

        out.eyes[i].world_transform = eye_xf;
        out.eyes[i].view_matrix = eye_xf.ToVulkanViewMat4();
        out.eyes[i].projection_matrix =
            BuildReverseZAsymmetricProjection(frame_.eye_fov[i], near_z, far_z);
    }

    out.culling_tangents = ComputeCombinedCullingTangents(
        frame_.eye_fov[0], frame_.eye_fov[1], config_.culling_margin_scale);
    out.valid = true;
    return out;
}

ArmCannonOutput PrimeVrBridge::ComputeArmCannonTransform(
    const Vec3& player_eye_world,
    const PrimeTransform& body_camera_xf) noexcept {
    ArmCannonOutput out{};
    if (!frame_.immersive) {
        cannon_smoother_.Reset();
        return out;
    }

    const Pose6DoF& dom_raw =
        config_.use_right_hand ? frame_.right_controller : frame_.left_controller;
    const Pose6DoF& off_raw =
        config_.use_right_hand ? frame_.left_controller : frame_.right_controller;

    if (!dom_raw.valid) {
        cannon_smoother_.Reset();
        return out;
    }

    const Pose6DoF smoothed = cannon_smoother_.Update(dom_raw);
    const float scale = config_.units_per_meter;
    const Quat body_yaw = ExtractBodyYaw(body_camera_xf);

    // PrimedGun position offsets: x right, y up, z back (VR axes), scaled to Prime units.
    const Vec3 base = ComputeTrackingBaseVr();
    const Vec3 rel_vr = smoothed.position - base;
    const Vec3 rel_prime =
        VrToPrimeVec(rel_vr) * scale +
        Vec3{config_.cannon_pos_offset_m.x * scale,
             -config_.cannon_pos_offset_m.z * scale,
             config_.cannon_pos_offset_m.y * scale};

    const Vec3 world_pos = player_eye_world + body_yaw.Rotate(rel_prime);

    // PrimedGun local rotation offsets: yaw (+Z), pitch (+X), roll (-Y).
    const Quat rot_offsets =
        Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, config_.cannon_rot_offset_deg.y * kDegToRad) *
        Quat::FromAxisAngle({1.0f, 0.0f, 0.0f}, config_.cannon_rot_offset_deg.x * kDegToRad) *
        Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, -config_.cannon_rot_offset_deg.z * kDegToRad);

    Quat world_rot = (body_yaw * VrToPrimeQuat(smoothed.orientation) * rot_offsets).Normalized();

    // Optional two-handed off-hand stabilization: when the off-hand grips near the barrel/foregrip,
    // steer & stabilize the aim axis toward the dominant-to-off-hand vector.
    if (config_.two_handed_stabilization && off_raw.valid && scale > 1e-6f) {
        const Vec3 off_world_pos = TrackingPointToWorld(off_raw.position, player_eye_world, body_yaw);
        const Vec3 hand_vec = off_world_pos - world_pos;
        const float dist_m = hand_vec.Length() / scale;
        if (dist_m > 0.03f && dist_m <= config_.two_handed_engage_distance_m) {
            const Vec3 two_hand_fwd = NormalizeOr(hand_vec, world_rot.Rotate({0.0f, 1.0f, 0.0f}));
            const Vec3 dom_up = world_rot.Rotate({0.0f, 0.0f, 1.0f});
            Vec3 right = Cross(two_hand_fwd, dom_up);
            if (right.LengthSq() <= 1e-6f) {
                right = world_rot.Rotate({1.0f, 0.0f, 0.0f});
            }
            right = NormalizeOr(right, {1.0f, 0.0f, 0.0f});
            const Vec3 up = NormalizeOr(Cross(right, two_hand_fwd), {0.0f, 0.0f, 1.0f});
            const Quat two_hand_rot = QuatFromPrimeBasis(right, two_hand_fwd, up);
            const float blend = std::clamp(config_.two_handed_blend, 0.0f, 1.0f);
            world_rot = Quat::Nlerp(world_rot, two_hand_rot, blend);
            out.two_handed_active = true;
        }
    }

    out.cannon_transform = {world_pos, world_rot};
    out.aim_origin = world_pos;
    out.aim_direction = NormalizeOr(world_rot.Rotate({0.0f, 1.0f, 0.0f}), {0.0f, 1.0f, 0.0f});

    // PrimedGun BASE_MODEL_FORWARD_BACK_OFFSET (-0.080m) + user model offset.
    const Vec3 model_local{
        config_.cannon_model_offset_m.x * scale,
        (config_.model_forward_back_offset_m + config_.cannon_model_offset_m.y) * scale,
        config_.cannon_model_offset_m.z * scale,
    };
    out.model_offset_world = world_rot.Rotate(model_local);
    out.model_transform = {world_pos + out.model_offset_world, world_rot};
    out.tracked = true;
    return out;
}

void PrimeVrBridge::ResetCannonSmoothing() noexcept {
    cannon_smoother_.Reset();
}

void PrimeVrBridge::BeginMorphBall(const PrimeTransform& first_person_camera_xf) noexcept {
    const PrimeTransform head_xf = ComputeHeadBillboardTransform(first_person_camera_xf);
    morph_ball_yaw_rad_ = YawFromForwardPrime(head_xf.Forward());
    morph_ball_yaw_initialized_ = true;
    morph_ball_active_ = true;
}

void PrimeVrBridge::EndMorphBall() noexcept {
    morph_ball_active_ = false;
    morph_ball_yaw_initialized_ = false;
}

void PrimeVrBridge::SnapTurnMorphBallYaw(float delta_yaw_rad) noexcept {
    morph_ball_yaw_rad_ = WrapAnglePi(morph_ball_yaw_rad_ + delta_yaw_rad);
    morph_ball_yaw_initialized_ = true;
}

MorphBallComfortOutput PrimeVrBridge::UpdateMorphBallComfort(
    const Vec3& ball_world_pos,
    const PrimeTransform& raw_ball_camera_xf,
    float dt_sec) noexcept {
    if (!morph_ball_yaw_initialized_) {
        morph_ball_yaw_rad_ = YawFromForwardPrime(raw_ball_camera_xf.Forward());
        morph_ball_yaw_initialized_ = true;
    }

    if (config_.morph_ball_yaw_follow_rate_rad_s > 0.0f && dt_sec > 0.0f) {
        const Vec3 raw_fwd = raw_ball_camera_xf.Forward();
        if (raw_fwd.x * raw_fwd.x + raw_fwd.y * raw_fwd.y > 1e-6f) {
            const float target_yaw = YawFromForwardPrime(raw_fwd);
            const float diff = WrapAnglePi(target_yaw - morph_ball_yaw_rad_);
            const float max_step = config_.morph_ball_yaw_follow_rate_rad_s * dt_sec;
            morph_ball_yaw_rad_ =
                WrapAnglePi(morph_ball_yaw_rad_ + std::clamp(diff, -max_step, max_step));
        }
    }

    MorphBallComfortOutput out{};
    out.stabilized_yaw_rad = morph_ball_yaw_rad_;
    out.horizon_locked = config_.morph_ball_horizon_lock;

    Quat cam_rot = raw_ball_camera_xf.orientation;
    if (config_.morph_ball_horizon_lock) {
        // Pure yaw about world +Z: strictly zero pitch and zero roll regardless of ball tumbling.
        cam_rot = Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, morph_ball_yaw_rad_);
    }

    const Vec3 fwd = NormalizeOr(cam_rot.Rotate({0.0f, 1.0f, 0.0f}), {0.0f, 1.0f, 0.0f});
    const Vec3 cam_pos = ball_world_pos - fwd * config_.morph_ball_camera_distance +
                         Vec3{0.0f, 0.0f, config_.morph_ball_camera_height};

    out.camera_transform = {cam_pos, cam_rot};
    return out;
}

PrimeTransform PrimeVrBridge::ComputeHeadBillboardTransform(
    const PrimeTransform& body_camera_xf) const noexcept {
    if (!frame_.immersive || !frame_.head.valid) {
        return body_camera_xf;
    }

    const Quat lean_inv = Quat::FromAxisAngle({1.0f, 0.0f, 0.0f},
                                              -config_.lean_back_degrees * kDegToRad);
    const Quat head_local_rot = (lean_inv * VrToPrimeQuat(frame_.head.orientation)).Normalized();
    const Quat full_rot = (body_camera_xf.orientation * head_local_rot).Normalized();

    // Upright billboard basis: keep head yaw and pitch, strip head roll.
    const Vec3 fwd = NormalizeOr(full_rot.Rotate({0.0f, 1.0f, 0.0f}), {0.0f, 1.0f, 0.0f});
    Vec3 right = Cross(fwd, {0.0f, 0.0f, 1.0f});
    if (right.Length() < 1e-3f) {
        right = full_rot.Rotate({1.0f, 0.0f, 0.0f});
    }
    right = NormalizeOr(right, {1.0f, 0.0f, 0.0f});
    const Vec3 up = NormalizeOr(Cross(right, fwd), {0.0f, 0.0f, 1.0f});

    Vec3 offset_prime{};
    if (frame_.base_valid) {
        const Vec3 from_base = frame_.head.position - frame_.tracking_base_position;
        offset_prime = lean_inv.Rotate(VrToPrimeVec(from_base)) * config_.units_per_meter;
    }
    const Vec3 head_pos = body_camera_xf.position + body_camera_xf.TransformVector(offset_prime);
    return {head_pos, QuatFromPrimeBasis(right, fwd, up)};
}

} // namespace primevr::bridge
