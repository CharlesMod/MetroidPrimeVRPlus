#include "hd_assets/material_registry.hpp"
#include "prime_bridge/prime_txtr_hook.hpp"
#include "prime_bridge/prime_vr_bridge.hpp"

#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>

namespace {

bool Near(float a, float b, float eps = 1e-4f) { return std::fabs(a - b) <= eps; }

std::array<float, 4> MulMat4Vec4(const primevr::Mat4& m, const std::array<float, 4>& v) {
    std::array<float, 4> out{0.0f, 0.0f, 0.0f, 0.0f};
    for (int row = 0; row < 4; ++row) {
        out[row] = m.At(0, row) * v[0] + m.At(1, row) * v[1] + m.At(2, row) * v[2] +
                   m.At(3, row) * v[3];
    }
    return out;
}

void TestStereoEyeSeparationAndReverseZ() {
    using namespace primevr;
    using namespace primevr::bridge;

    PrimeVrBridgeConfig cfg{};
    cfg.units_per_meter = 1.5f;
    PrimeVrBridge bridge(cfg);

    VrTrackingFrame frame{};
    frame.immersive = true;
    frame.ipd_meters = 0.064f; // 64 mm IPD -> 0.096 Prime units
    frame.head.valid = true;
    frame.head.position = {0.0f, 1.65f, 0.0f};
    frame.head.orientation = Quat::Identity();
    frame.base_valid = true;
    frame.tracking_base_position = {0.0f, 1.65f, 0.0f};
    frame.eye_fov[0] = {-0.95f, 0.78f, 0.85f, -0.88f};
    frame.eye_fov[1] = {-0.78f, 0.95f, 0.85f, -0.88f};
    bridge.UpdateTracking(frame);

    const PrimeTransform body_cam{{10.0f, 20.0f, 3.0f}, Quat::Identity()};
    const float near_z = 0.2f;
    const float far_z = 500.0f;
    const StereoEyeOutput stereo = bridge.ComputeStereoEyeTransforms(body_cam, near_z, far_z);

    assert(stereo.valid);
    const Vec3 left_pos = stereo.eyes[0].world_transform.position;
    const Vec3 right_pos = stereo.eyes[1].world_transform.position;
    const Vec3 sep = right_pos - left_pos;

    const float expected_ipd_prime = 0.064f * 1.5f; // 0.096 Prime units
    assert(Near(sep.Length(), expected_ipd_prime));
    assert(Near(sep.x, expected_ipd_prime));
    assert(Near(sep.y, 0.0f));
    assert(Near(sep.z, 0.0f));

    // Verify reverse-Z projection with view matrix: a point near_z ahead of left eye maps to ndc.z == 1.0
    const Vec3 near_pt = left_pos + stereo.eyes[0].world_transform.Forward() * near_z;
    const auto view_near = MulMat4Vec4(stereo.eyes[0].view_matrix, {near_pt.x, near_pt.y, near_pt.z, 1.0f});
    assert(Near(view_near[0], 0.0f) && Near(view_near[1], 0.0f) && Near(view_near[2], -near_z));
    const auto clip_near = MulMat4Vec4(stereo.eyes[0].projection_matrix, view_near);
    assert(Near(clip_near[2] / clip_near[3], 1.0f, 1e-3f));

    // A point far_z ahead maps to ndc.z == 0.0
    const Vec3 far_pt = left_pos + stereo.eyes[0].world_transform.Forward() * far_z;
    const auto view_far = MulMat4Vec4(stereo.eyes[0].view_matrix, {far_pt.x, far_pt.y, far_pt.z, 1.0f});
    const auto clip_far = MulMat4Vec4(stereo.eyes[0].projection_matrix, view_far);
    assert(Near(clip_far[2] / clip_far[3], 0.0f, 1e-3f));

    // Widened culling tangents cover both asymmetric eyes with margin
    assert(stereo.culling_tangents.tan_half_width > std::tan(0.95f));
    assert(stereo.culling_tangents.tan_half_height > std::tan(0.88f));

    // Rotated head (90 deg yaw left in VR = +90 deg about +Y_vr -> +90 deg about +Z_prime)
    frame.head.orientation = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 0.5f * kPi);
    bridge.UpdateTracking(frame);
    const StereoEyeOutput rotated = bridge.ComputeStereoEyeTransforms(body_cam, near_z, far_z);
    const Vec3 rot_sep =
        rotated.eyes[1].world_transform.position - rotated.eyes[0].world_transform.position;
    assert(Near(rot_sep.Length(), expected_ipd_prime));
    assert(Near(rot_sep.x, 0.0f) && Near(rot_sep.y, expected_ipd_prime) && Near(rot_sep.z, 0.0f));

    std::cout << "[PASS] Stereo eye separation (IPD * 1.5), reverse-Z projection & culling tangents\n";
}

void TestArmCannonAimAndTwoHandedStabilization() {
    using namespace primevr;
    using namespace primevr::bridge;

    PrimeVrBridgeConfig cfg{};
    cfg.units_per_meter = 1.5f;
    cfg.use_right_hand = true;
    cfg.model_forward_back_offset_m = -0.080f;
    cfg.two_handed_stabilization = true;
    cfg.two_handed_engage_distance_m = 0.35f;
    cfg.two_handed_blend = 0.80f;
    PrimeVrBridge bridge(cfg);

    VrTrackingFrame frame{};
    frame.immersive = true;
    frame.base_valid = true;
    frame.tracking_base_position = {0.0f, 1.6f, 0.0f};
    frame.head.valid = true;
    frame.head.position = {0.0f, 1.6f, 0.0f};

    // Dominant right hand 0.20m right, 0.20m below eye, 0.30m forward (-Z in VR)
    frame.right_controller.valid = true;
    frame.right_controller.position = {0.20f, 1.40f, -0.30f};
    frame.right_controller.orientation = Quat::Identity();

    // Off-hand far away (1.0m left) -> one-handed mode
    frame.left_controller.valid = true;
    frame.left_controller.position = {-0.80f, 1.40f, -0.30f};
    frame.left_controller.orientation = Quat::Identity();

    bridge.UpdateTracking(frame);

    const Vec3 player_eye{0.0f, 0.0f, 2.0f};
    const PrimeTransform body_cam{player_eye, Quat::Identity()};

    const ArmCannonOutput one_hand = bridge.ComputeArmCannonTransform(player_eye, body_cam);
    assert(one_hand.tracked);
    assert(!one_hand.two_handed_active);

    // Expected position in Prime units: eye + (0.20, +0.30, -0.20) * 1.5 = (0.30, 0.45, 1.70)
    assert(Near(one_hand.aim_origin.x, 0.30f));
    assert(Near(one_hand.aim_origin.y, 0.45f));
    assert(Near(one_hand.aim_origin.z, 1.70f));
    assert(Near(one_hand.aim_direction.x, 0.0f));
    assert(Near(one_hand.aim_direction.y, 1.0f));
    assert(Near(one_hand.aim_direction.z, 0.0f));

    // Model offset should be -0.080m * 1.5 = -0.12f Prime units along +Y aim direction
    assert(Near(one_hand.model_offset_world.x, 0.0f));
    assert(Near(one_hand.model_offset_world.y, -0.12f));
    assert(Near(one_hand.model_offset_world.z, 0.0f));
    assert(Near(one_hand.model_transform.position.y, one_hand.aim_origin.y - 0.12f));

    // Bring off-hand to grip barrel: 0.20m forward (-Z_vr) and 0.10m up (+Y_vr) from right hand
    // Distance = sqrt(0.20^2 + 0.10^2) = 0.2236m <= 0.35m -> engages two-handed stabilization!
    frame.left_controller.position = {0.20f, 1.50f, -0.50f};
    // Simulate a sudden wrist jitter yaw on right hand (20 deg)
    frame.right_controller.orientation = Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 20.0f * kDegToRad);
    bridge.ResetCannonSmoothing();
    bridge.UpdateTracking(frame);

    const ArmCannonOutput two_hand = bridge.ComputeArmCannonTransform(player_eye, body_cam);
    assert(two_hand.tracked);
    assert(two_hand.two_handed_active);
    // Aim should pitch upward (+Z) toward the off-hand foregrip and damp the 20-deg wrist yaw jitter
    assert(two_hand.aim_direction.z > 0.30f);
    assert(std::fabs(two_hand.aim_direction.x) < 0.15f);
    assert(Near(two_hand.aim_direction.Length(), 1.0f));

    std::cout << "[PASS] 6DoF arm cannon pose, -0.080m model offset & two-handed stabilization\n";
}

void TestMorphBallComfortHorizonLock() {
    using namespace primevr;
    using namespace primevr::bridge;

    PrimeVrBridgeConfig cfg{};
    cfg.morph_ball_horizon_lock = true;
    cfg.morph_ball_yaw_follow_rate_rad_s = 0.0f; // Full comfort yaw lock
    cfg.morph_ball_camera_distance = 5.0f;
    cfg.morph_ball_camera_height = 2.0f;
    PrimeVrBridge bridge(cfg);

    VrTrackingFrame frame{};
    frame.immersive = true;
    frame.head.valid = true;
    frame.head.orientation = Quat::Identity();
    bridge.UpdateTracking(frame);

    // Enter Morph Ball facing +Y (yaw = 0)
    const PrimeTransform fp_cam{{0.0f, 0.0f, 2.0f}, Quat::Identity()};
    bridge.BeginMorphBall(fp_cam);

    // Simulate aggressive ball rolling: raw camera pitches 45 deg, rolls 60 deg, yaws 70 deg
    const Quat wild_roll =
        Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, 70.0f * kDegToRad) *
        Quat::FromAxisAngle({1.0f, 0.0f, 0.0f}, 45.0f * kDegToRad) *
        Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 60.0f * kDegToRad);
    const PrimeTransform raw_ball_cam{{0.0f, -5.0f, 3.0f}, wild_roll};
    const Vec3 ball_pos{10.0f, 25.0f, 1.0f};

    const MorphBallComfortOutput comfort =
        bridge.UpdateMorphBallComfort(ball_pos, raw_ball_cam, 1.0f / 60.0f);

    assert(comfort.horizon_locked);
    assert(Near(comfort.stabilized_yaw_rad, 0.0f));

    // Strictly level horizon: Up == (0, 0, 1), zero pitch and zero roll
    const Vec3 up = comfort.camera_transform.Up();
    const Vec3 fwd = comfort.camera_transform.Forward();
    const Vec3 right = comfort.camera_transform.Right();
    assert(Near(up.x, 0.0f) && Near(up.y, 0.0f) && Near(up.z, 1.0f));
    assert(Near(fwd.z, 0.0f));
    assert(Near(right.z, 0.0f));

    // Camera positioned behind (-Y * 5) and above (+Z * 2) the ball
    assert(Near(comfort.camera_transform.position.x, 10.0f));
    assert(Near(comfort.camera_transform.position.y, 20.0f));
    assert(Near(comfort.camera_transform.position.z, 3.0f));

    // Snap turn 90 deg left (+pi/2)
    bridge.SnapTurnMorphBallYaw(0.5f * kPi);
    const MorphBallComfortOutput turned =
        bridge.UpdateMorphBallComfort(ball_pos, raw_ball_cam, 1.0f / 60.0f);
    assert(Near(turned.camera_transform.Up().z, 1.0f));
    assert(Near(turned.camera_transform.Forward().x, -1.0f));
    assert(Near(turned.camera_transform.Forward().y, 0.0f));
    assert(Near(turned.camera_transform.position.x, 15.0f));
    assert(Near(turned.camera_transform.position.y, 25.0f));

    bridge.EndMorphBall();
    std::cout << "[PASS] Morph Ball horizon-lock & yaw-stabilized comfort camera\n";
}

void TestDrawPassRoutingAndHeadBillboard() {
    using namespace primevr;
    using namespace primevr::bridge;

    PrimeVrBridge bridge;
    VrTrackingFrame frame{};
    frame.immersive = true;
    frame.head.valid = true;
    // Head tilted 35 deg roll about -Z_vr (+Y_prime) and pitched 20 deg up
    frame.head.orientation =
        Quat::FromAxisAngle({1.0f, 0.0f, 0.0f}, 20.0f * kDegToRad) *
        Quat::FromAxisAngle({0.0f, 0.0f, -1.0f}, 35.0f * kDegToRad);
    bridge.UpdateTracking(frame);

    assert(bridge.ActiveDrawPass() == DrawPass::World);
    assert(bridge.ShouldParticlesFaceHead());

    bridge.BeginDrawPass(DrawPass::Visor);
    assert(bridge.ActiveDrawPass() == DrawPass::Visor);
    assert(!bridge.ShouldParticlesFaceHead()); // Visor pass is already head-locked

    bridge.BeginDrawPass(DrawPass::Menu);
    assert(bridge.ActiveDrawPass() == DrawPass::Menu);
    assert(!bridge.ShouldParticlesFaceHead());

    bridge.EndDrawPass();
    assert(bridge.ActiveDrawPass() == DrawPass::World);
    assert(bridge.ShouldParticlesFaceHead());

    // Head billboard must keep pitch/yaw but strip head roll (Right.z == 0)
    const PrimeTransform billboard = bridge.ComputeHeadBillboardTransform(PrimeTransform::Identity());
    assert(Near(billboard.Right().z, 0.0f));
    assert(billboard.Forward().z > 0.30f);

    std::cout << "[PASS] Visor/World/Menu draw pass routing & upright head billboarding\n";
}

void TestPrimeTxtrHookPriorityAndLru() {
    using namespace primevr::assets;
    using namespace primevr::bridge;
    namespace fs = std::filesystem;

    const fs::path tmp_pack = fs::temp_directory_path() / "primevr_bridge_txtr_test_pack";
    fs::remove_all(tmp_pack);
    fs::create_directories(tmp_pack / "native");
    fs::create_directories(tmp_pack / "dolphin");

    auto touch = [](const fs::path& p) {
        std::ofstream f(p);
        f << "stub";
    };

    // Register both Native TXTR PBR override AND Dolphin HD override for a shared texture
    touch(tmp_pack / "native" / "0xAABBCCDD_albedo.ktx2");
    touch(tmp_pack / "native" / "0xAABBCCDD_normal.ktx2");
    touch(tmp_pack / "native" / "0xAABBCCDD_orm.ktx2");

    const std::string dolphin_key_shared =
        BuildDolphinTextureKey(256, 256, 0x1122334455667788ULL, 14);
    assert(dolphin_key_shared == "tex1_256x256_1122334455667788_14");
    touch(tmp_pack / "dolphin" / (dolphin_key_shared + ".dds"));

    const std::string dolphin_key_only =
        BuildDolphinTextureKey(128, 128, 0x99aabbccddeeff00ULL, 6);
    touch(tmp_pack / "dolphin" / (dolphin_key_only + ".png"));
    touch(tmp_pack / "dolphin" / (dolphin_key_only + "_normal.png"));

    MaterialRegistry registry;
    assert(registry.ScanDirectory(tmp_pack) == 6);

    PrimeTxtrHook hook(registry, /*lru_capacity=*/2);

    // 1. Both native ID and Dolphin key present -> Native TXTR PBR wins!
    const auto& res_native = hook.Resolve(0xAABBCCDDu, dolphin_key_shared);
    assert(res_native.tier == TextureOverrideTier::NativeTxtrPbr);
    assert(res_native.IsOverridden());
    assert(res_native.HasPbrMaps());
    assert(!res_native.override_material->is_dolphin_pack);

    // 2. Native ID not in registry, Dolphin key present -> Dolphin HD pack wins!
    const auto& res_dolphin = hook.Resolve(0x12345678u, dolphin_key_only);
    assert(res_dolphin.tier == TextureOverrideTier::DolphinHdPack);
    assert(res_dolphin.IsOverridden());
    assert(res_dolphin.HasPbrMaps());
    assert(res_dolphin.override_material->is_dolphin_pack);

    // Cache hit on entry 1 (promotes 0xAABBCCDD to MRU, making 0x12345678 LRU)
    const auto& res_native_hit = hook.Resolve(0xAABBCCDDu, dolphin_key_shared);
    assert(res_native_hit.tier == TextureOverrideTier::NativeTxtrPbr);
    assert(hook.Stats().hits == 1);
    assert(hook.Stats().misses == 2);

    // 3. Neither present -> Original GC texture fallback (also evicts LRU entry since capacity=2)
    const auto& res_orig = hook.Resolve(0xCAFEBABEu, "tex1_64x64_0000000000000001_4");
    assert(res_orig.tier == TextureOverrideTier::OriginalGc);
    assert(!res_orig.IsOverridden());
    assert(!res_orig.HasPbrMaps());
    assert(hook.Stats().evictions == 1);
    assert(hook.Stats().current_entries == 2);

    // Invalidate clears cache
    hook.InvalidateCache();
    assert(hook.Stats().current_entries == 0);

    fs::remove_all(tmp_pack);
    std::cout << "[PASS] PrimeTxtrHook priority (Native PBR > Dolphin HD > Original GC) & LRU cache\n";
}

} // namespace

int main() {
    TestStereoEyeSeparationAndReverseZ();
    TestArmCannonAimAndTwoHandedStabilization();
    TestMorphBallComfortHorizonLock();
    TestDrawPassRoutingAndHeadBillboard();
    TestPrimeTxtrHookPriorityAndLru();
    std::cout << "[PASS] All PrimeBridge tests passed!\n";
    return 0;
}
