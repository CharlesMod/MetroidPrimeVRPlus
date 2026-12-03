#pragma once

#include "vr_core/pose_predictor.hpp"
#include "vr_core/vr_math.hpp"

#include <array>
#include <cstdint>

namespace primevr::bridge {

// Metroid Prime world transform (+X right, +Y forward, +Z up).
struct PrimeTransform {
    Vec3 position{};
    Quat orientation = Quat::Identity();

    static constexpr PrimeTransform Identity() noexcept { return {}; }

    Vec3 Right() const noexcept { return orientation.Rotate({1.0f, 0.0f, 0.0f}); }
    Vec3 Forward() const noexcept { return orientation.Rotate({0.0f, 1.0f, 0.0f}); }
    Vec3 Up() const noexcept { return orientation.Rotate({0.0f, 0.0f, 1.0f}); }

    Vec3 TransformPoint(const Vec3& local_pt) const noexcept {
        return position + orientation.Rotate(local_pt);
    }

    Vec3 TransformVector(const Vec3& local_vec) const noexcept {
        return orientation.Rotate(local_vec);
    }

    // Builds a column-major 4x4 world transform matrix.
    Mat4 ToMat4() const noexcept;

    // Builds a column-major 4x4 view matrix mapping Prime world space (+X right, +Y fwd, +Z up)
    // into right-handed camera space (+X right, +Y up, -Z forward) for Vulkan projection.
    Mat4 ToVulkanViewMat4() const noexcept;
};

// Replaces Aurora's OpenXR draw routing with clean multiview/visor pass routing.
enum class DrawPass : uint8_t {
    World = 0, // Stereoscopic 3D world & world-space particles
    Visor = 1, // Head-locked helmet visor HUD & visor effects (rain, frost, goo)
    Menu = 2,  // Anchored/floating pause menu, logbook, and map overlays
};

// Per-frame VR tracking snapshot supplied by the native OpenVR/streaming/HMD backend (zero OpenXR).
struct VrTrackingFrame {
    Pose6DoF head{};
    Pose6DoF left_controller{};
    Pose6DoF right_controller{};
    Vec3 tracking_base_position{}; // VR tracking origin/recenter base in meters
    bool base_valid = false;
    std::array<EyeFov, 2> eye_fov{}; // 0 = Left, 1 = Right
    float ipd_meters = 0.063f;       // Interpupillary distance in meters
    bool immersive = true;
};

struct PrimeVrBridgeConfig {
    float units_per_meter = 1.5f;          // Metroid Prime world scale (1.5 Prime units = 1 m)
    float lean_back_degrees = 0.0f;        // Pitch-back comfort tilt about +X right axis
    bool use_right_hand = true;            // Dominant hand for Samus's Arm Cannon

    // PrimedGun calibration constants (in meters / degrees).
    float model_forward_back_offset_m = -0.080f; // BASE_MODEL_FORWARD_BACK_OFFSET
    Vec3 cannon_pos_offset_m{};                  // VR-space position offset (x right, y up, z back)
    Vec3 cannon_rot_offset_deg{};                // Local rotation offsets (x pitch, y yaw, z roll)
    Vec3 cannon_model_offset_m{};                // User model offset in Prime-local meters
    float cannon_smooth_keep = 0.24f;            // Exponential smoothing keep factor
    float cannon_snap_distance_m = 2.0f;         // Snap threshold for tracking glitches

    // Two-handed off-hand stabilization for steady long-range aiming.
    bool two_handed_stabilization = true;
    float two_handed_engage_distance_m = 0.35f; // Max distance between hands to engage stabilization
    float two_handed_blend = 0.75f;             // Blend factor toward two-handed aim axis [0, 1]

    // Stereo frustum culling safety margin.
    float culling_margin_scale = 1.05f;

    // Morph Ball VR comfort settings.
    bool morph_ball_horizon_lock = true;
    float morph_ball_yaw_follow_rate_rad_s = 0.0f; // 0 = full yaw lock; >0 = gentle comfort slew
    float morph_ball_camera_distance = 5.0f;       // Trailing distance in Prime world units
    float morph_ball_camera_height = 2.0f;         // Elevation above ball center in Prime units
};

struct StereoEyeTransform {
    PrimeTransform world_transform{};
    Mat4 view_matrix{};
    Mat4 projection_matrix{};
};

struct StereoEyeOutput {
    std::array<StereoEyeTransform, 2> eyes{}; // 0 = Left, 1 = Right
    PrimeTransform head_world_transform{};
    CullingTangents culling_tangents{};
    bool valid = false;
};

struct ArmCannonOutput {
    PrimeTransform cannon_transform{}; // Smoothed 6DoF aim transform in Prime world space
    PrimeTransform model_transform{};  // Rendered arm cannon model transform (with -0.080m offset)
    Vec3 model_offset_world{};         // World-space offset from aim pose to rendered model
    Vec3 aim_origin{};                 // World-space aim ray origin
    Vec3 aim_direction{0.0f, 1.0f, 0.0f}; // Unit world-space aim ray direction
    bool tracked = false;
    bool two_handed_active = false;
};

struct MorphBallComfortOutput {
    PrimeTransform camera_transform{}; // Horizon-locked, yaw-stabilized third-person camera
    float stabilized_yaw_rad = 0.0f;
    bool horizon_locked = true;
};

// Zero-OpenXR bridge layer connecting PrimeVR's native 6DoF tracking & math
// to Metroid Prime's CCameraManager, CPlayer, CGameArea, and CCubeRenderer.
class PrimeVrBridge {
public:
    explicit PrimeVrBridge(const PrimeVrBridgeConfig& config = {}) noexcept;

    void SetConfig(const PrimeVrBridgeConfig& config) noexcept;
    const PrimeVrBridgeConfig& Config() const noexcept { return config_; }

    // Supplies the latest 6DoF tracking snapshot (or predicts it forward to target_time_ns).
    void UpdateTracking(const VrTrackingFrame& frame) noexcept;
    void UpdateTrackingPredicted(const VrTrackingFrame& frame,
                                 uint64_t target_time_ns,
                                 float max_prediction_sec = 0.050f) noexcept;

    // Room-scale horizontal displacement already consumed by CPlayer collision (in VR meters).
    void SetRoomScaleConsumed(const Vec3& consumed_vr_meters) noexcept;
    PrimeTransform ApplyRoomScaleCameraOffset(const PrimeTransform& camera_xf) const noexcept;

    // Computes per-eye Prime world transforms, Vulkan view & reverse-Z asymmetric projections,
    // and widened culling tangents for CCameraManager / CGameArea / CCubeRenderer.
    StereoEyeOutput ComputeStereoEyeTransforms(const PrimeTransform& body_camera_xf,
                                               float near_z = 0.1f,
                                               float far_z = 1000.0f) const noexcept;

    // Computes smoothed 6DoF arm cannon transform in Prime world space, world-space aim ray,
    // rendered model offset (-0.080m base), and optional two-handed off-hand stabilization.
    ArmCannonOutput ComputeArmCannonTransform(const Vec3& player_eye_world,
                                              const PrimeTransform& body_camera_xf) noexcept;
    void ResetCannonSmoothing() noexcept;

    // Morph Ball VR comfort camera: latches entry yaw, locks horizon (zero pitch/roll),
    // and stabilizes yaw so ball rolling never induces VR motion sickness.
    void BeginMorphBall(const PrimeTransform& first_person_camera_xf) noexcept;
    void EndMorphBall() noexcept;
    void SnapTurnMorphBallYaw(float delta_yaw_rad) noexcept;
    MorphBallComfortOutput UpdateMorphBallComfort(const Vec3& ball_world_pos,
                                                  const PrimeTransform& raw_ball_camera_xf,
                                                  float dt_sec) noexcept;

    // Clean stereo draw pass routing replacing Aurora's OpenXR route globals.
    void BeginDrawPass(DrawPass pass) noexcept { active_pass_ = pass; }
    void EndDrawPass() noexcept { active_pass_ = DrawPass::World; }
    DrawPass ActiveDrawPass() const noexcept { return active_pass_; }

    // Particles billboard toward the head in World pass only (Visor pass is already head-locked).
    bool ShouldParticlesFaceHead() const noexcept {
        return frame_.immersive && active_pass_ == DrawPass::World;
    }

    // Upright head-facing transform (head yaw + pitch, no roll) for CPU billboards & scan icons.
    PrimeTransform ComputeHeadBillboardTransform(const PrimeTransform& body_camera_xf) const noexcept;

private:
    Quat ExtractBodyYaw(const PrimeTransform& camera_xf) const noexcept;
    Quat ComputeHeadLocalRotation() const noexcept;
    Vec3 ComputeTrackingBaseVr() const noexcept;
    Vec3 TrackingPointToWorld(const Vec3& vr_point,
                              const Vec3& player_eye_world,
                              const Quat& body_yaw) const noexcept;

    PrimeVrBridgeConfig config_{};
    VrTrackingFrame frame_{};
    CannonSmoother cannon_smoother_;
    Vec3 room_scale_consumed_vr_{};
    DrawPass active_pass_ = DrawPass::World;

    bool morph_ball_active_ = false;
    bool morph_ball_yaw_initialized_ = false;
    float morph_ball_yaw_rad_ = 0.0f;
};

} // namespace primevr::bridge
