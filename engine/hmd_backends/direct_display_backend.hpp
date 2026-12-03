#pragma once

#include "../vr_core/hmd_backend.hpp"
#include "lens_distortion.hpp"

#include <string>

namespace primevr::hmd {

struct DirectDisplayCapabilities {
    bool has_vk_khr_display = false;
    bool has_vk_ext_direct_mode = false;
    bool has_vk_ext_acquire_drm = false;
    bool ReadyForDirectScanout() const noexcept {
        return has_vk_khr_display && has_vk_ext_direct_mode && has_vk_ext_acquire_drm;
    }
};

// Zero-OpenXR, zero-SteamVR Linux DRM/Vulkan direct-display backend for
// tethered Valve Index (90/120/144 Hz) and HTC Vive (90 Hz OLED).
class DirectDisplayHmdBackend final : public IHmdBackend {
public:
    explicit DirectDisplayHmdBackend(HmdOpticalProfile profile);
    ~DirectDisplayHmdBackend() override;

    const char* BackendName() const noexcept override { return "LinuxDirectDisplay(DRM/Vulkan)"; }
    const HmdOpticalProfile& Profile() const noexcept override { return profile_; }

    bool Initialize() override;
    void Shutdown() noexcept override;
    bool IsConnected() const noexcept override { return initialized_; }

    bool PollFrameState(uint64_t target_display_time_ns, HmdFrameState& out) override;
    bool SubmitStereoFrame(const StereoFrameSubmission& submission) override;
    void TriggerHaptic(uint8_t hand, float amplitude, float frequency_hz,
                       uint32_t duration_us) override;

    // Probes libvulkan.so.1 for VK_KHR_display / VK_EXT_direct_mode_display / VK_EXT_acquire_drm_display.
    static DirectDisplayCapabilities ProbeVulkanDirectDisplay();

    const DirectDisplayCapabilities& Capabilities() const noexcept { return caps_; }
    const DistortionMesh& EyeDistortionMesh() const noexcept { return distortion_mesh_; }
    uint64_t SubmittedFrames() const noexcept { return submitted_frames_; }

private:
    HmdOpticalProfile profile_;
    DirectDisplayCapabilities caps_{};
    DistortionMesh distortion_mesh_{};
    bool initialized_ = false;
    uint64_t frame_counter_ = 0;
    uint64_t submitted_frames_ = 0;
};

} // namespace primevr::hmd
