#pragma once

#include "../vr_core/hmd_backend.hpp"

#include <string>

namespace primevr::hmd {

// Zero-OpenXR dynamic OpenVR backend (dlopen("libopenvr_api.so")).
// Enables full Valve Index (Lighthouse 2.0 + Knuckles finger tracking + 144 Hz)
// and HTC Vive (Lighthouse 1.0 + Vive Wands + 90 Hz OLED) on Bazzite Linux
// whenever SteamVR is installed, with zero compile-time OpenVR SDK headers.
class OpenVrHmdBackend final : public IHmdBackend {
public:
    explicit OpenVrHmdBackend(HmdOpticalProfile fallback_profile = MakeValveIndexProfile(120.0f));
    ~OpenVrHmdBackend() override;

    const char* BackendName() const noexcept override { return "OpenVR(DynamicLighthouse)"; }
    const HmdOpticalProfile& Profile() const noexcept override { return profile_; }

    bool Initialize() override;
    void Shutdown() noexcept override;
    bool IsConnected() const noexcept override { return connected_; }

    bool PollFrameState(uint64_t target_display_time_ns, HmdFrameState& out) override;
    bool SubmitStereoFrame(const StereoFrameSubmission& submission) override;
    void TriggerHaptic(uint8_t hand, float amplitude, float frequency_hz,
                       uint32_t duration_us) override;

    // Checks common Linux / Bazzite SteamVR paths for libopenvr_api.so without initializing a session.
    static bool IsRuntimeAvailable(std::string* resolved_path_out = nullptr);

    const std::string& LastStatus() const noexcept { return last_status_; }

private:
    HmdOpticalProfile profile_;
    void* openvr_lib_ = nullptr;
    bool connected_ = false;
    uint64_t frame_counter_ = 0;
    std::string last_status_;
};

} // namespace primevr::hmd
