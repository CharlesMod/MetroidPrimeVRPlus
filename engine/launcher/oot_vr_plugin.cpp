#include "oot_vr_plugin.hpp"

#include <algorithm>
#include <cmath>

namespace primevr::launcher {
namespace {

inline Vec3 Cross(const Vec3& a, const Vec3& b) noexcept {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

inline float Dot(const Vec3& a, const Vec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 Normalize(const Vec3& v) noexcept {
    const float len = v.Length();
    return (len > 1e-6f) ? (v * (1.0f / len)) : Vec3{0.0f, 0.0f, -1.0f};
}

} // namespace

GamePluginInfo OcarinaOfTimeVrPlugin::Info() const {
    GamePluginInfo info{};
    info.id = "oot";
    info.display_name = "The Legend of Zelda: Ocarina of Time (VR + HD/PBR)";
    info.native_sim_hz = 60.0f; // Ship of Harkinian interpolated 60 Hz mode
    info.units_per_meter = 55.0f; // N64 Hyrule world units per meter
    info.supports_hd_pbr = true;
    info.supports_6dof_melee = true;
    return info;
}

bool OcarinaOfTimeVrPlugin::Initialize(const LaunchOptions& opts,
                                       const assets::MaterialRegistry& materials) {
    (void)opts;
    (void)materials;
    total_ticks_ = 0;
    last_sword_ = {};
    initialized_ = true;
    return true;
}

void OcarinaOfTimeVrPlugin::TickSimulation(float fixed_dt_sec,
                                           const HmdFrameState& hmd,
                                           IHmdBackend& backend) {
    (void)fixed_dt_sec;
    if (!initialized_) {
        return;
    }
    total_ticks_++;
    last_sword_ = EvaluateSwordSwing(hmd.right_hand.pose);
    if (last_sword_.is_heavy_slash) {
        // Tactile whoosh feedback on heavy Master Sword swings
        backend.TriggerHaptic(/*hand=*/1, 0.45f, 160.0f, 18'000);
    }
}

void OcarinaOfTimeVrPlugin::RenderStereoFrame(uint64_t frame_index,
                                              float sim_alpha,
                                              const HmdFrameState& hmd) {
    (void)frame_index;
    (void)sim_alpha;
    (void)hmd;
}

void OcarinaOfTimeVrPlugin::Shutdown() noexcept { initialized_ = false; }

SwordSwingResult OcarinaOfTimeVrPlugin::EvaluateSwordSwing(const Pose6DoF& sword_hand,
                                                           float blade_length_m,
                                                           float min_swing_speed_mps,
                                                           float heavy_swing_speed_mps) noexcept {
    SwordSwingResult out{};
    if (!sword_hand.valid) {
        return out;
    }

    // Blade points along controller local -Z (forward)
    const Vec3 blade_vec = sword_hand.orientation.Rotate({0.0f, 0.0f, -blade_length_m});
    out.hilt_pos = sword_hand.position;
    out.tip_pos = sword_hand.position + blade_vec;

    // Linear velocity of the blade tip: v_tip = v_hand + omega x r_blade
    const Vec3 rotational_vel = Cross(sword_hand.angular_velocity, blade_vec);
    out.swing_velocity = sword_hand.linear_velocity + rotational_vel;
    out.blade_tip_speed_mps = out.swing_velocity.Length();

    if (out.blade_tip_speed_mps >= min_swing_speed_mps) {
        out.is_swinging = true;
        out.is_heavy_slash = (out.blade_tip_speed_mps >= heavy_swing_speed_mps);
        const float t = std::clamp(
            (out.blade_tip_speed_mps - min_swing_speed_mps) /
                std::max(heavy_swing_speed_mps - min_swing_speed_mps, 0.1f),
            0.0f,
            1.0f);
        out.damage_multiplier = 1.0f + t; // 1.0x normal slash -> 2.0x heavy slash
    }
    return out;
}

ShieldBlockResult OcarinaOfTimeVrPlugin::EvaluateShieldBlock(
    const Pose6DoF& shield_hand,
    const Vec3& incoming_attack_dir) noexcept {
    ShieldBlockResult out{};
    if (!shield_hand.valid) {
        return out;
    }
    // Shield face normal points along controller local -Z; incoming attack travels toward Link,
    // so a well-aligned block has shield_normal opposing incoming_attack_dir.
    const Vec3 shield_normal = Normalize(shield_hand.orientation.Rotate({0.0f, 0.0f, -1.0f}));
    const Vec3 attack_unit = Normalize(incoming_attack_dir);
    out.alignment_dot = -Dot(shield_normal, attack_unit);
    out.blocking = (out.alignment_dot >= 0.65f);
    if (out.blocking) {
        const float shove_speed = Dot(shield_hand.linear_velocity, shield_normal);
        out.active_parry = (shove_speed >= 1.5f);
    }
    return out;
}

BowAimResult OcarinaOfTimeVrPlugin::EvaluateBowAim(const Pose6DoF& bow_hand,
                                                   const Pose6DoF& string_hand,
                                                   bool string_trigger_held,
                                                   float max_draw_m) noexcept {
    BowAimResult out{};
    if (!bow_hand.valid || !string_hand.valid || !string_trigger_held) {
        return out;
    }
    const Vec3 delta = bow_hand.position - string_hand.position;
    const float dist = delta.Length();
    if (dist < 0.08f) {
        return out;
    }
    out.drawing = true;
    out.draw_ratio = std::clamp((dist - 0.08f) / std::max(max_draw_m - 0.08f, 0.05f), 0.0f, 1.0f);
    out.aim_origin = bow_hand.position;
    out.aim_direction = delta * (1.0f / dist);
    return out;
}

bool OcarinaOfTimeVrPlugin::IsOcarinaAtMouth(const Pose6DoF& head,
                                             const Pose6DoF& hand,
                                             float threshold_m) noexcept {
    if (!head.valid || !hand.valid) {
        return false;
    }
    // Approximate mouth ~8 cm below eye center, 5 cm forward
    const Vec3 mouth_pos = head.position + head.orientation.Rotate({0.0f, -0.08f, -0.05f});
    return (hand.position - mouth_pos).Length() <= threshold_m;
}

} // namespace primevr::launcher
