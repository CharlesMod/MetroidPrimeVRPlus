#include "prime_game_loop.hpp"

#include "../hmd_backends/lens_distortion.hpp"
#include "../stream_protocol/udp_transport.hpp"

#include <algorithm>
#include <cmath>

namespace primevr::bridge {
namespace {

vk::IntraRefreshConfig MakeIntraRefreshConfig(const HmdOpticalProfile& profile) {
    vk::IntraRefreshConfig cfg{};
    cfg.frame_width = profile.eye_width * 2;
    cfg.frame_height = profile.eye_height;
    cfg.block_size = 16;
    cfg.cycle_duration_frames = 30;
    cfg.axis = vk::IntraRefreshAxis::Columns;
    return cfg;
}

} // namespace

PrimeGameLoop::PrimeGameLoop(IHmdBackend& backend,
                             const assets::MaterialRegistry& material_registry,
                             const PrimeVrBridgeConfig& vr_config)
    : backend_(backend),
      bridge_(vr_config),
      txtr_hook_(material_registry, 2048),
      intra_refresh_(MakeIntraRefreshConfig(backend.Profile())) {
    base_camera_.position = {0.0f, 0.0f, 1.65f * vr_config.units_per_meter};
    base_camera_.orientation = Quat::Identity();
}

void PrimeGameLoop::SetMorphBallActive(bool active, const Vec3& ball_world_pos) {
    if (active && !morph_ball_active_) {
        bridge_.BeginMorphBall(base_camera_);
    } else if (!active && morph_ball_active_) {
        bridge_.EndMorphBall();
    }
    morph_ball_active_ = active;
    ball_world_pos_ = ball_world_pos;
}

bool PrimeGameLoop::StepFrame(double dt_sec,
                              uint64_t now_ns,
                              const GameLoopCallbacks& callbacks) {
    const uint64_t t_start = stream::NowNanos();

    // Clamp huge frame spikes (e.g. window drag or pause) to prevent simulation spiral of death.
    const double clamped_dt = std::clamp(dt_sec, 0.0, 0.100);
    const auto& profile = backend_.Profile();
    const uint64_t frame_period_ns =
        static_cast<uint64_t>(1'000'000'000.0 / std::max(profile.default_refresh_hz, 60.0f));
    const uint64_t predicted_display_ns = now_ns + frame_period_ns;

    HmdFrameState hmd{};
    if (!backend_.PollFrameState(predicted_display_ns, hmd) || !hmd.tracking_valid) {
        stats_.dropped_polls++;
        return false;
    }

    // Feed HMD poses into PrimeVrBridge
    VrTrackingFrame tracking{};
    tracking.head = hmd.head;
    tracking.left_controller = hmd.left_hand.pose;
    tracking.right_controller = hmd.right_hand.pose;
    tracking.eye_fov = {hmd.left_eye_fov, hmd.right_eye_fov};
    tracking.ipd_meters = hmd.ipd_meters;
    tracking.immersive = true;
    bridge_.UpdateTracking(tracking);

    // Compute smoothed 6DoF arm cannon pose
    const ArmCannonOutput cannon =
        bridge_.ComputeArmCannonTransform(base_camera_.position, base_camera_);

    // Fixed 60 Hz Metroid Prime simulation step(s)
    sim_accumulator_ += clamped_dt;
    int steps = 0;
    while (sim_accumulator_ >= kFixedSimDt && steps < kMaxSimStepsPerFrame) {
        if (callbacks.on_sim_tick) {
            callbacks.on_sim_tick(static_cast<float>(kFixedSimDt), hmd, cannon);
        }
        sim_accumulator_ -= kFixedSimDt;
        stats_.sim_ticks++;
        steps++;
    }

    // Build stereo camera transforms & Vulkan UBO
    RenderFrameContext ctx{};
    ctx.frame_index = stats_.rendered_frames + 1;
    ctx.sim_alpha = static_cast<float>(std::clamp(sim_accumulator_ / kFixedSimDt, 0.0, 1.0));
    ctx.hmd_frame = hmd;
    ctx.arm_cannon = cannon;
    ctx.is_morph_ball = morph_ball_active_;

    PrimeTransform active_cam = base_camera_;
    if (morph_ball_active_) {
        ctx.morph_ball_camera = bridge_.UpdateMorphBallComfort(
            ball_world_pos_, base_camera_, static_cast<float>(clamped_dt));
        active_cam = ctx.morph_ball_camera.camera_transform;
    }

    ctx.stereo_eyes = bridge_.ComputeStereoEyeTransforms(active_cam, 0.1f, 1000.0f);

    // Apply outward display canting (e.g. Valve Index +/-5 degrees) if configured on the HMD.
    if (std::fabs(profile.cant_angle_deg) > 1e-5f) {
        for (int eye = 0; eye < 2; ++eye) {
            ctx.stereo_eyes.eyes[eye].world_transform.orientation =
                hmd::ComputeCantedEyeOrientation(
                    ctx.stereo_eyes.eyes[eye].world_transform.orientation,
                    eye,
                    profile.cant_angle_deg);
            ctx.stereo_eyes.eyes[eye].view_matrix =
                ctx.stereo_eyes.eyes[eye].world_transform.ToVulkanViewMat4();
        }
    }

    // Populate std140 StereoCameraUBO directly from the Prime bridge's per-eye matrices
    for (int eye = 0; eye < 2; ++eye) {
        const auto& e = ctx.stereo_eyes.eyes[eye];
        ctx.camera_ubo.view[eye] = e.view_matrix;
        ctx.camera_ubo.proj[eye] = e.projection_matrix;
        ctx.camera_ubo.view_proj[eye] = vk::MultiplyMat4(e.projection_matrix, e.view_matrix);
        ctx.camera_ubo.eye_world_pos[eye] = {
            e.world_transform.position.x,
            e.world_transform.position.y,
            e.world_transform.position.z,
            1.0f,
        };
    }
    ctx.camera_ubo.frame_params = {
        static_cast<float>(now_ns) * 1e-9f,
        0.1f,
        1000.0f,
        static_cast<float>(hmd.head.pose_id & 0xFFFFFFu),
    };

    ctx.intra_refresh = intra_refresh_.ComputeFrameRegion(ctx.frame_index - 1);

    // Ordered stereo draw passes: World -> Visor -> Menu
    constexpr DrawPass kPassOrder[] = {DrawPass::World, DrawPass::Visor, DrawPass::Menu};
    const size_t ubo_slot = late_latch_ring_.AcquireSlot(ctx.frame_index);
    for (DrawPass pass : kPassOrder) {
        bridge_.BeginDrawPass(pass);
        if (callbacks.on_render_pass) {
            callbacks.on_render_pass(pass, ctx, txtr_hook_);
        }
    }
    bridge_.EndDrawPass();

    // GPU Late-Latching: overwrite the persistently mapped StereoCameraUBO slot
    // right before GPU submission so vertex shaders use the freshest HMD pose.
    late_latch_ring_.Latch(ubo_slot, ctx.camera_ubo, hmd.head.pose_id);

    // Submit stereo frame to the active HMD backend (Quest 3 UDP / Index DRM / OpenVR)
    StereoFrameSubmission sub{};
    sub.frame_id = ctx.frame_index;
    sub.pose_id = hmd.head.pose_id;
    sub.render_timestamp_ns = now_ns;
    sub.codec = 2; // AV1
    sub.is_idr = (ctx.frame_index == 1);
    if (callbacks.on_prepare_submission) {
        callbacks.on_prepare_submission(ctx, sub);
    }

    if (backend_.SubmitStereoFrame(sub)) {
        stats_.submitted_frames++;
    }

    stats_.rendered_frames++;
    const uint64_t work_ns = stream::NowNanos() - t_start;
    pacer_.RecordWorkDurationNs(work_ns);
    const double frame_ms = static_cast<double>(work_ns) * 1e-6;
    total_frame_ms_ += frame_ms;
    stats_.avg_frame_ms = total_frame_ms_ / static_cast<double>(stats_.rendered_frames);
    return true;
}

} // namespace primevr::bridge
