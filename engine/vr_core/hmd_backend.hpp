#pragma once

#include "pose_predictor.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace primevr {

enum class HmdModel : uint8_t {
    Unknown = 0,
    MetaQuest3 = 1,
    ValveIndex = 2,
    HtcVive = 3,
};

enum class ControllerType : uint8_t {
    Unknown = 0,
    QuestTouchPlus = 1,
    ValveIndexKnuckles = 2,
    HtcViveWand = 3,
};

struct LensDistortionParams {
    // Radial polynomial distortion coefficients for R, G, B (chromatic aberration correction).
    float k1_r = 0.0f, k2_r = 0.0f;
    float k1_g = 0.0f, k2_g = 0.0f;
    float k1_b = 0.0f, k2_b = 0.0f;
    float optical_center_u = 0.5f;
    float optical_center_v = 0.5f;
};

struct HmdOpticalProfile {
    HmdModel model = HmdModel::Unknown;
    std::string display_name;
    uint32_t eye_width = 1440;
    uint32_t eye_height = 1600;
    float default_refresh_hz = 90.0f;
    std::vector<float> supported_refresh_hz;
    // Outward horizontal display canting angle per eye in degrees (Valve Index = 5.0 deg).
    float cant_angle_deg = 0.0f;
    float default_ipd_meters = 0.064f;
    // OLED black-level floor clamp (e.g. HTC Vive OLED mura/black-smear mitigation).
    float oled_black_floor = 0.0f;
    EyeFov default_left_fov{};
    EyeFov default_right_fov{};
    LensDistortionParams distortion{};
    ControllerType default_controller = ControllerType::Unknown;
    bool is_wireless_stream = false;
    bool requires_lens_distortion_pass = false;
};

struct ControllerState {
    Pose6DoF pose{};
    ControllerType type = ControllerType::Unknown;
    uint32_t buttons_mask = 0;
    float trigger = 0.0f;
    float grip = 0.0f;
    float grip_force = 0.0f; // Valve Index Knuckles capacitive/force squeeze
    float stick_x = 0.0f;    // Thumbstick (Quest/Index) or Trackpad X (Vive Wand)
    float stick_y = 0.0f;    // Thumbstick (Quest/Index) or Trackpad Y (Vive Wand)
    // 5-finger curl [0 = open, 1 = closed]: thumb, index, middle, ring, pinky (Index Knuckles)
    std::array<float, 5> finger_curl{0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    bool has_finger_tracking = false;
};

struct HmdFrameState {
    uint64_t frame_index = 0;
    uint64_t predicted_display_time_ns = 0;
    Pose6DoF head{};
    ControllerState left_hand{};
    ControllerState right_hand{};
    EyeFov left_eye_fov{};
    EyeFov right_eye_fov{};
    float ipd_meters = 0.064f;
    bool tracking_valid = false;
};

struct StereoFrameSubmission {
    uint64_t frame_id = 0;
    uint64_t pose_id = 0;
    uint64_t render_timestamp_ns = 0;
    const uint8_t* encoded_payload = nullptr; // Used by wireless streamer (AV1/HEVC)
    size_t encoded_bytes = 0;
    uint8_t codec = 2; // 2 = AV1
    bool is_idr = false;
    uint64_t left_vk_image_handle = 0;  // Used by direct-display / OpenVR Vulkan submit
    uint64_t right_vk_image_handle = 0;
};

// Zero-OpenXR pluggable HMD hardware abstraction layer.
// Implemented by QuestStreamHmdBackend, DirectDisplayHmdBackend (Index/Vive DRM),
// and OpenVrHmdBackend (Index/Vive Lighthouse via dynamic libopenvr_api.so).
class IHmdBackend {
public:
    virtual ~IHmdBackend() = default;

    virtual const char* BackendName() const noexcept = 0;
    virtual const HmdOpticalProfile& Profile() const noexcept = 0;

    virtual bool Initialize() = 0;
    virtual void Shutdown() noexcept = 0;
    virtual bool IsConnected() const noexcept = 0;

    virtual bool PollFrameState(uint64_t target_display_time_ns, HmdFrameState& out) = 0;
    virtual bool SubmitStereoFrame(const StereoFrameSubmission& submission) = 0;
    virtual void TriggerHaptic(uint8_t hand, float amplitude, float frequency_hz,
                               uint32_t duration_us) = 0;
};

// Built-in optical & hardware profiles for Quest 3, Valve Index, and HTC Vive.
HmdOpticalProfile MakeQuest3Profile();
HmdOpticalProfile MakeValveIndexProfile(float refresh_hz = 120.0f);
HmdOpticalProfile MakeHtcViveProfile();

} // namespace primevr
