#pragma once

#include "../hd_assets/material_registry.hpp"
#include "../renderer_vk/late_latch_ubo.hpp"
#include "../renderer_vk/multiview_pbr_pipeline.hpp"
#include "../vr_core/hmd_backend.hpp"
#include "../vr_core/jit_pacer.hpp"
#include "prime_txtr_hook.hpp"
#include "prime_vr_bridge.hpp"

#include <cstdint>
#include <functional>

namespace primevr::bridge {

struct RenderFrameContext {
    uint64_t frame_index = 0;
    float sim_alpha = 0.0f; // Interpolation factor [0, 1) between 60 Hz sim ticks
    HmdFrameState hmd_frame{};
    StereoEyeOutput stereo_eyes{};
    ArmCannonOutput arm_cannon{};
    MorphBallComfortOutput morph_ball_camera{};
    vk::StereoCameraUBO camera_ubo{};
    vk::IntraRefreshRegion intra_refresh{};
    bool is_morph_ball = false;
};

struct GameLoopCallbacks {
    // Runs at a deterministic fixed 60 Hz (Metroid Prime GameCube physics cadence).
    std::function<void(float fixed_dt_sec, const HmdFrameState&, const ArmCannonOutput&)> on_sim_tick;

    // Runs once per VR display refresh (72/80/90/120/144 Hz) inside each draw pass.
    std::function<void(DrawPass pass, const RenderFrameContext&, PrimeTxtrHook&)> on_render_pass;

    // Optional provider returning encoded stereo payload for wireless backends (Quest 3 AV1).
    std::function<void(const RenderFrameContext&, StereoFrameSubmission&)> on_prepare_submission;
};

struct GameLoopStats {
    uint64_t rendered_frames = 0;
    uint64_t sim_ticks = 0;
    uint64_t submitted_frames = 0;
    uint64_t dropped_polls = 0;
    double avg_frame_ms = 0.0;
};

// Orchestrates Metroid Prime's fixed 60 Hz simulation decoupled from 90/120/144 Hz
// VR rendering across Quest 3 (wireless), Valve Index (tethered), and HTC Vive (tethered).
class PrimeGameLoop {
public:
    PrimeGameLoop(IHmdBackend& backend,
                  const assets::MaterialRegistry& material_registry,
                  const PrimeVrBridgeConfig& vr_config = {});

    // Executes one VR render frame with elapsed wall-clock delta dt_sec.
    // Runs 0..max_sim_steps_per_frame fixed 60 Hz ticks, updates stereo VR state,
    // invokes World -> Visor -> Menu draw passes, and submits to the active HMD backend.
    bool StepFrame(double dt_sec, uint64_t now_ns, const GameLoopCallbacks& callbacks);

    void SetMorphBallActive(bool active, const Vec3& ball_world_pos = {});
    void SetBaseCameraTransform(const PrimeTransform& base_camera) noexcept {
        base_camera_ = base_camera;
    }
    void SetPlayerPosition(const Vec3& prime_world_pos) noexcept {
        ball_world_pos_ = prime_world_pos;
    }

    PrimeVrBridge& Bridge() noexcept { return bridge_; }
    PrimeTxtrHook& TextureHook() noexcept { return txtr_hook_; }
    JitFramePacer& Pacer() noexcept { return pacer_; }
    vk::LateLatchUboRing& LateLatchRing() noexcept { return late_latch_ring_; }
    const GameLoopStats& Stats() const noexcept { return stats_; }

private:
    static constexpr double kFixedSimDt = 1.0 / 60.0;
    static constexpr int kMaxSimStepsPerFrame = 4;

    IHmdBackend& backend_;
    PrimeVrBridge bridge_;
    PrimeTxtrHook txtr_hook_;
    vk::CyclicIntraRefreshPlanner intra_refresh_;
    JitFramePacer pacer_;
    vk::LateLatchUboRing late_latch_ring_;

    PrimeTransform base_camera_{};
    Vec3 ball_world_pos_{};
    bool morph_ball_active_ = false;
    double sim_accumulator_ = 0.0;
    double total_frame_ms_ = 0.0;
    GameLoopStats stats_{};
};

} // namespace primevr::bridge
