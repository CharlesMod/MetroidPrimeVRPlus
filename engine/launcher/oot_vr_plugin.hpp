#pragma once

#include "game_plugin.hpp"

namespace primevr::launcher {

struct SwordSwingResult {
    bool is_swinging = false;
    bool is_heavy_slash = false;
    float blade_tip_speed_mps = 0.0f;
    float damage_multiplier = 0.0f;
    Vec3 hilt_pos{};
    Vec3 tip_pos{};
    Vec3 swing_velocity{};
};

struct ShieldBlockResult {
    bool blocking = false;
    bool active_parry = false;
    float alignment_dot = 0.0f;
};

struct BowAimResult {
    bool drawing = false;
    float draw_ratio = 0.0f; // [0, 1]
    Vec3 aim_origin{};
    Vec3 aim_direction{0.0f, 0.0f, -1.0f};
};

// The Legend of Zelda: Ocarina of Time VR Plugin (Ship of Harkinian / N64 decomp target).
// Brings 6DoF velocity-based Master Sword melee combat, off-hand Hylian Shield blocking/parrying,
// two-handed Fairy Bow drawing, Ocarina-to-mouth gesture detection, and HD+PBR texture overrides.
class OcarinaOfTimeVrPlugin final : public IVrGamePlugin {
public:
    GamePluginInfo Info() const override;
    bool Initialize(const LaunchOptions& opts,
                    const assets::MaterialRegistry& materials) override;
    void TickSimulation(float fixed_dt_sec, const HmdFrameState& hmd,
                        IHmdBackend& backend) override;
    void RenderStereoFrame(uint64_t frame_index, float sim_alpha,
                           const HmdFrameState& hmd) override;
    void Shutdown() noexcept override;

    // Evaluates physical 6DoF sword swing velocity at the blade tip (hilt + omega x r)
    // to gate combat hitboxes and scale damage.
    static SwordSwingResult EvaluateSwordSwing(const Pose6DoF& sword_hand,
                                               float blade_length_m = 0.85f,
                                               float min_swing_speed_mps = 1.8f,
                                               float heavy_swing_speed_mps = 4.2f) noexcept;

    // Evaluates whether the off-hand shield faces an incoming attack vector,
    // and whether a forward shove qualifies as an active parry.
    static ShieldBlockResult EvaluateShieldBlock(const Pose6DoF& shield_hand,
                                                 const Vec3& incoming_attack_dir) noexcept;

    // Evaluates two-handed Fairy Bow draw length and aim direction.
    static BowAimResult EvaluateBowAim(const Pose6DoF& bow_hand,
                                       const Pose6DoF& string_hand,
                                       bool string_trigger_held,
                                       float max_draw_m = 0.55f) noexcept;

    // Detects raising the Ocarina controller near the headset mouth position.
    static bool IsOcarinaAtMouth(const Pose6DoF& head, const Pose6DoF& hand,
                                 float threshold_m = 0.22f) noexcept;

    const SwordSwingResult& LastSwordState() const noexcept { return last_sword_; }
    uint64_t TotalTicks() const noexcept { return total_ticks_; }

private:
    bool initialized_ = false;
    SwordSwingResult last_sword_{};
    uint64_t total_ticks_ = 0;
};

} // namespace primevr::launcher
