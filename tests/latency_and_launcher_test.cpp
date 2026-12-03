#include "../engine/launcher/oot_vr_plugin.hpp"
#include "../engine/renderer_vk/late_latch_ubo.hpp"
#include "../engine/stream_protocol/protocol.hpp"
#include "../engine/vr_core/jit_pacer.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

namespace {

void TestJitRunningStartPacer() {
    using namespace primevr;

    JitPacerConfig cfg{};
    cfg.target_refresh_hz = 90.0f; // 11.111 ms period
    cfg.min_margin_ms = 0.75;
    JitFramePacer pacer(cfg);

    // Simulate RTX 5080 rendering Metroid Prime in 1.8 ms consistently
    for (int i = 0; i < 20; ++i) {
        pacer.RecordWorkDurationNs(1'800'000ULL);
    }

    const uint64_t now_ns = 1'000'000'000ULL;
    const uint64_t scanout_ns = now_ns + 11'111'000ULL;
    const uint64_t wake_ns = pacer.ComputeWakeTimeNs(scanout_ns);
    const double saved_ms = static_cast<double>(wake_ns - now_ns) * 1e-6;

    // Should delay frame start by ~8+ ms instead of rendering immediately and sitting stale
    assert(saved_ms > 7.5 && saved_ms < 9.5);
    std::cout << "[PASS] JIT Running-Start Pacer (RTX 5080 1.8ms render -> saved " << saved_ms
              << " ms frame-to-photon)\n";
}

void TestGpuLateLatchUboRing() {
    using namespace primevr::vk;

    LateLatchUboRing ring;
    const size_t slot = ring.AcquireSlot(42);
    StereoCameraUBO ubo{};
    ubo.frame_params[3] = 777.0f;
    ring.Latch(slot, ubo, 777);

    assert(ring.LastLatchedPoseId(slot) == 777);
    assert(std::fabs(ring.ReadSlot(slot).frame_params[3] - 777.0f) < 1e-4f);
    assert(ring.TotalLatches() == 1);
    std::cout << "[PASS] GPU Late-Latching StereoCameraUBO ring\n";
}

void TestSubFrameSlicedStreaming() {
    using namespace primevr::stream;

    // 4 horizontal slices of a stereo AV1 frame
    constexpr uint8_t kSlices = 4;
    std::vector<uint8_t> slice_data(3500, 0xCC);
    uint32_t seq = 1;
    FrameReassembler reassembler(16);

    // Send Slice 0 completely BEFORE Slices 1..3 are even created -> must emit immediately!
    auto s0_pkts = FragmentVideoSlice(99, 0, kSlices, 4001, 123456ULL, 2, true, slice_data.data(),
                                      slice_data.size(), seq);
    std::optional<ReassembledFrame> s0_done;
    for (const auto& p : s0_pkts) {
        if (auto r = reassembler.PushFragment(p.data(), p.size())) {
            s0_done = std::move(r);
        }
    }
    assert(s0_done.has_value());
    assert(s0_done->frame_id == 99);
    assert(s0_done->slice_index == 0 && s0_done->slice_count == kSlices);
    assert(s0_done->pose_id == 4001);
    assert(s0_done->payload == slice_data);

    std::cout << "[PASS] Sub-frame 4-slice pipelining (Slice 0 emitted immediately for Quest 3 decode)\n";
}

void TestGenericLauncherAndOotVrPlugin() {
    using namespace primevr;
    using namespace primevr::launcher;

    GamePluginRegistry registry;
    registry.Register(std::make_unique<OcarinaOfTimeVrPlugin>());
    IVrGamePlugin* oot = registry.Find("oot");
    assert(oot != nullptr);
    assert(oot->Info().supports_6dof_melee);

    // 1. Resting sword hand should NOT trigger a swing
    Pose6DoF hand{};
    hand.position = {0.3f, 1.1f, -0.3f};
    hand.orientation = Quat::Identity();
    hand.linear_velocity = {0.2f, 0.0f, 0.0f};
    hand.angular_velocity = {0.0f, 0.0f, 0.0f};
    hand.valid = true;
    auto rest = OcarinaOfTimeVrPlugin::EvaluateSwordSwing(hand);
    assert(!rest.is_swinging);

    // 2. Fast Master Sword slash (wrist flick + arm velocity -> tip speed > 4.2 m/s -> heavy slash!)
    hand.linear_velocity = {2.5f, 0.0f, 0.0f};
    hand.angular_velocity = {0.0f, -4.0f, 0.0f}; // Yaw whip swinging blade tip in +X
    auto heavy = OcarinaOfTimeVrPlugin::EvaluateSwordSwing(hand);
    assert(heavy.is_swinging);
    assert(heavy.is_heavy_slash);
    assert(heavy.damage_multiplier >= 1.99f);

    // 3. Off-hand Hylian Shield block + active parry
    Pose6DoF shield{};
    shield.position = {-0.3f, 1.2f, -0.4f};
    shield.orientation = Quat::Identity(); // Shield faces -Z
    shield.linear_velocity = {0.0f, 0.0f, -2.0f}; // Shoving shield forward into attack
    shield.valid = true;
    auto parry = OcarinaOfTimeVrPlugin::EvaluateShieldBlock(shield, {0.0f, 0.0f, 1.0f});
    assert(parry.blocking && parry.active_parry);

    // 4. Two-handed Fairy Bow drawing
    Pose6DoF bow_hand{};
    bow_hand.position = {0.0f, 1.4f, -0.65f};
    bow_hand.valid = true;
    Pose6DoF string_hand{};
    string_hand.position = {0.0f, 1.4f, -0.15f};
    string_hand.valid = true;
    auto bow = OcarinaOfTimeVrPlugin::EvaluateBowAim(bow_hand, string_hand, true);
    assert(bow.drawing && bow.draw_ratio > 0.85f && bow.aim_direction.z < -0.99f);

    // 5. Ocarina raised to mouth
    Pose6DoF head{};
    head.position = {0.0f, 1.65f, 0.0f};
    head.orientation = Quat::Identity();
    head.valid = true;
    Pose6DoF ocarina_hand{};
    ocarina_hand.position = {0.0f, 1.55f, -0.12f};
    ocarina_hand.valid = true;
    assert(OcarinaOfTimeVrPlugin::IsOcarinaAtMouth(head, ocarina_hand));

    std::cout << "[PASS] Generic VR Launcher + Ocarina of Time VR (Master Sword 6DoF swing="
              << heavy.blade_tip_speed_mps << " m/s, Shield Parry, Bow, Ocarina)\n";
}

} // namespace

int main() {
    TestJitRunningStartPacer();
    TestGpuLateLatchUboRing();
    TestSubFrameSlicedStreaming();
    TestGenericLauncherAndOotVrPlugin();
    std::cout << "[PASS] All Ultra-Low-Latency & Generic VR Launcher tests passed!\n";
    return 0;
}
