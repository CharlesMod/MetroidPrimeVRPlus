#include "hmd_backend.hpp"

namespace primevr {

HmdOpticalProfile MakeQuest3Profile() {
    HmdOpticalProfile p{};
    p.model = HmdModel::MetaQuest3;
    p.display_name = "Meta Quest 3 (Wireless AV1 Stream)";
    p.eye_width = 2064;
    p.eye_height = 2208;
    p.default_refresh_hz = 90.0f;
    p.supported_refresh_hz = {72.0f, 80.0f, 90.0f, 120.0f};
    p.cant_angle_deg = 0.0f;
    p.default_ipd_meters = 0.063f;
    p.oled_black_floor = 0.0f;
    p.default_left_fov = {-0.94f, 0.78f, 0.84f, -0.88f};
    p.default_right_fov = {-0.78f, 0.94f, 0.84f, -0.88f};
    p.default_controller = ControllerType::QuestTouchPlus;
    p.is_wireless_stream = true;
    p.requires_lens_distortion_pass = false; // Handled on Quest 3 ATW compositor
    return p;
}

HmdOpticalProfile MakeValveIndexProfile(float refresh_hz) {
    HmdOpticalProfile p{};
    p.model = HmdModel::ValveIndex;
    p.display_name = "Valve Index (Tethered Lighthouse 2.0)";
    p.eye_width = 1440;
    p.eye_height = 1600;
    p.default_refresh_hz = refresh_hz;
    p.supported_refresh_hz = {80.0f, 90.0f, 120.0f, 144.0f};
    // Valve Index panels are canted outward by 5 degrees per eye for wide horizontal FOV.
    p.cant_angle_deg = 5.0f;
    p.default_ipd_meters = 0.064f;
    p.oled_black_floor = 0.0f; // Fast-switching LCD
    p.default_left_fov = {-1.01f, 0.82f, 0.94f, -0.94f};
    p.default_right_fov = {-0.82f, 1.01f, 0.94f, -0.94f};
    // Dual-element lens radial + subtle RGB chromatic aberration correction
    p.distortion = {0.145f, 0.042f, 0.135f, 0.038f, 0.125f, 0.035f, 0.5f, 0.5f};
    p.default_controller = ControllerType::ValveIndexKnuckles;
    p.is_wireless_stream = false;
    p.requires_lens_distortion_pass = true;
    return p;
}

HmdOpticalProfile MakeHtcViveProfile() {
    HmdOpticalProfile p{};
    p.model = HmdModel::HtcVive;
    p.display_name = "HTC Vive (Tethered Lighthouse 1.0)";
    p.eye_width = 1080;
    p.eye_height = 1200;
    p.default_refresh_hz = 90.0f;
    p.supported_refresh_hz = {90.0f};
    p.cant_angle_deg = 0.0f;
    p.default_ipd_meters = 0.064f;
    // Slight non-zero black floor mitigates OLED purple smear in dark Prime corridors
    p.oled_black_floor = 2.0f / 255.0f;
    p.default_left_fov = {-0.96f, 0.88f, 0.95f, -0.95f};
    p.default_right_fov = {-0.88f, 0.96f, 0.95f, -0.95f};
    // Classic Vive Fresnel lens distortion + chromatic aberration coefficients
    p.distortion = {0.220f, 0.065f, 0.205f, 0.058f, 0.190f, 0.052f, 0.5f, 0.5f};
    p.default_controller = ControllerType::HtcViveWand;
    p.is_wireless_stream = false;
    p.requires_lens_distortion_pass = true;
    return p;
}

} // namespace primevr
