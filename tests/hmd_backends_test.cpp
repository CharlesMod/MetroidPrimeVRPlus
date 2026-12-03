#include "../engine/hmd_backends/direct_display_backend.hpp"
#include "../engine/hmd_backends/lens_distortion.hpp"
#include "../engine/hmd_backends/openvr_backend.hpp"
#include "../engine/hmd_backends/quest_stream_backend.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <memory>

namespace {

bool Near(float a, float b, float eps = 1e-4f) { return std::fabs(a - b) <= eps; }

void TestValveIndexOpticalAndDistortion() {
    using namespace primevr;
    using namespace primevr::hmd;

    const auto index_profile = MakeValveIndexProfile(144.0f);
    assert(index_profile.model == HmdModel::ValveIndex);
    assert(index_profile.eye_width == 1440 && index_profile.eye_height == 1600);
    assert(Near(index_profile.cant_angle_deg, 5.0f));
    assert(Near(index_profile.default_refresh_hz, 144.0f));

    // Verify +/- 5 degree outward canting rotates forward (-Z) symmetrically in X
    const Quat left_q = ComputeCantedEyeOrientation(Quat::Identity(), 0, index_profile.cant_angle_deg);
    const Quat right_q = ComputeCantedEyeOrientation(Quat::Identity(), 1, index_profile.cant_angle_deg);
    const Vec3 fwd_l = left_q.Rotate({0.0f, 0.0f, -1.0f});
    const Vec3 fwd_r = right_q.Rotate({0.0f, 0.0f, -1.0f});
    assert(fwd_l.x < -0.08f && fwd_r.x > 0.08f);
    assert(Near(fwd_l.x, -fwd_r.x));
    assert(Near(fwd_l.z, fwd_r.z));

    // Verify RGB chromatic aberration radial distortion mesh
    const auto mesh = GenerateLensDistortionMesh(index_profile.distortion, 16, 16);
    assert(mesh.vertices.size() == 17 * 17);
    assert(mesh.indices.size() == 16 * 16 * 6);
    // Corner vertex (0,0) should show R distorted farther out than G, and G farther than B
    const auto& corner = mesh.vertices[0];
    assert(corner.uv_r[0] < corner.uv_g[0]);
    assert(corner.uv_g[0] < corner.uv_b[0]);

    // Verify Valve Index Knuckles finger-curl + grip-force normalization
    ControllerState knuckles{};
    knuckles.type = ControllerType::ValveIndexKnuckles;
    knuckles.finger_curl = {0.1f, 0.2f, 0.9f, 0.9f, 0.9f};
    knuckles.grip_force = 0.5f;
    knuckles.stick_x = 0.05f;
    knuckles.stick_y = 0.05f;
    NormalizeControllerInputs(knuckles, 0.12f);
    assert(Near(knuckles.stick_x, 0.0f) && Near(knuckles.stick_y, 0.0f));
    assert(Near(knuckles.grip, 0.9f));

    std::cout << "[PASS] Valve Index profile, +/-5 deg canting, RGB distortion mesh & Knuckles\n";
}

void TestHtcViveProfileAndDirectDisplay() {
    using namespace primevr;
    using namespace primevr::hmd;

    const auto vive_profile = MakeHtcViveProfile();
    assert(vive_profile.model == HmdModel::HtcVive);
    assert(vive_profile.eye_width == 1080 && vive_profile.eye_height == 1200);
    assert(vive_profile.oled_black_floor > 0.0f);

    // Vive Wand trackpad clamping
    ControllerState wand{};
    wand.type = ControllerType::HtcViveWand;
    wand.stick_x = 1.0f;
    wand.stick_y = 1.0f;
    NormalizeControllerInputs(wand, 0.12f);
    const float mag = std::sqrt(wand.stick_x * wand.stick_x + wand.stick_y * wand.stick_y);
    assert(Near(mag, 1.0f));

    // Direct-display backend polymorphic check + live Linux Vulkan DRM probe
    std::unique_ptr<IHmdBackend> backend = std::make_unique<DirectDisplayHmdBackend>(vive_profile);
    assert(backend->Initialize());
    assert(backend->IsConnected());

    const auto caps = DirectDisplayHmdBackend::ProbeVulkanDirectDisplay();
    std::cout << "  Linux Direct-Display Probe: VK_KHR_display=" << caps.has_vk_khr_display
              << " VK_EXT_direct_mode_display=" << caps.has_vk_ext_direct_mode
              << " VK_EXT_acquire_drm_display=" << caps.has_vk_ext_acquire_drm << "\n";
    assert(caps.ReadyForDirectScanout());

    HmdFrameState frame{};
    assert(backend->PollFrameState(1'000'000ULL, frame));
    assert(frame.tracking_valid);
    assert(frame.left_hand.type == ControllerType::HtcViveWand);

    StereoFrameSubmission sub{};
    sub.frame_id = 1;
    sub.pose_id = frame.head.pose_id;
    assert(backend->SubmitStereoFrame(sub));

    std::cout << "[PASS] HTC Vive profile, OLED floor, Wand trackpad & Linux DRM DirectDisplay\n";
}

void TestOpenVrAndQuestBackends() {
    using namespace primevr;
    using namespace primevr::hmd;

    // Dynamic OpenVR runtime probe (safe whether or not SteamVR is installed/running)
    std::string ovr_path;
    const bool ovr_present = OpenVrHmdBackend::IsRuntimeAvailable(&ovr_path);
    std::cout << "  Dynamic OpenVR Probe: " << (ovr_present ? ovr_path : "not installed/idle")
              << "\n";
    OpenVrHmdBackend ovr_backend(MakeValveIndexProfile(120.0f));
    assert(ovr_backend.Profile().model == HmdModel::ValveIndex);

    // Quest 3 wireless backend polymorphic check
    std::unique_ptr<IHmdBackend> quest = std::make_unique<QuestStreamHmdBackend>(0, 2000);
    assert(quest->Initialize());
    assert(quest->Profile().model == HmdModel::MetaQuest3);
    assert(quest->Profile().is_wireless_stream);
    quest->Shutdown();

    std::cout << "[PASS] Dynamic OpenVR & Quest 3 wireless IHmdBackend polymorphism\n";
}

} // namespace

int main() {
    TestValveIndexOpticalAndDistortion();
    TestHtcViveProfileAndDirectDisplay();
    TestOpenVrAndQuestBackends();
    std::cout << "[PASS] All HMD Backend tests (Index, Vive, Quest 3) passed!\n";
    return 0;
}
