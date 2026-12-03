#include "direct_display_backend.hpp"
#include "../vr_core/platform_dynlib.hpp"

#include <cstring>
#include <vector>

namespace primevr::hmd {
namespace {

struct VkExtensionPropertiesRaw {
    char extensionName[256];
    uint32_t specVersion;
};

using PFN_vkEnumerateInstanceExtensionProperties =
    int32_t (*)(const char*, uint32_t*, VkExtensionPropertiesRaw*);

} // namespace

DirectDisplayHmdBackend::DirectDisplayHmdBackend(HmdOpticalProfile profile)
    : profile_(std::move(profile)) {}

DirectDisplayHmdBackend::~DirectDisplayHmdBackend() { Shutdown(); }

DirectDisplayCapabilities DirectDisplayHmdBackend::ProbeVulkanDirectDisplay() {
    DirectDisplayCapabilities caps{};
    void* lib = primevr::platform::OpenDynLib(primevr::platform::VulkanLibraryName());
    if (!lib) {
        return caps;
    }

    auto fn_enum = reinterpret_cast<PFN_vkEnumerateInstanceExtensionProperties>(
        primevr::platform::LoadDynSym(lib, "vkEnumerateInstanceExtensionProperties"));
    if (fn_enum) {
        uint32_t count = 0;
        if (fn_enum(nullptr, &count, nullptr) == 0 && count > 0) {
            std::vector<VkExtensionPropertiesRaw> exts(count);
            if (fn_enum(nullptr, &count, exts.data()) == 0) {
                for (const auto& e : exts) {
                    if (std::strcmp(e.extensionName, "VK_KHR_display") == 0) {
                        caps.has_vk_khr_display = true;
                    } else if (std::strcmp(e.extensionName, "VK_EXT_direct_mode_display") == 0) {
                        caps.has_vk_ext_direct_mode = true;
                    } else if (std::strcmp(e.extensionName, "VK_EXT_acquire_drm_display") == 0) {
                        caps.has_vk_ext_acquire_drm = true;
                    }
                }
            }
        }
    }

    primevr::platform::CloseDynLib(lib);
    return caps;
}

bool DirectDisplayHmdBackend::Initialize() {
    caps_ = ProbeVulkanDirectDisplay();
    distortion_mesh_ = GenerateLensDistortionMesh(profile_.distortion, 48, 48);
    frame_counter_ = 0;
    submitted_frames_ = 0;
    initialized_ = !distortion_mesh_.vertices.empty();
    return initialized_;
}

void DirectDisplayHmdBackend::Shutdown() noexcept { initialized_ = false; }

bool DirectDisplayHmdBackend::PollFrameState(uint64_t target_display_time_ns, HmdFrameState& out) {
    if (!initialized_) {
        return false;
    }
    out = HmdFrameState{};
    out.frame_index = ++frame_counter_;
    out.predicted_display_time_ns = target_display_time_ns;
    out.left_eye_fov = profile_.default_left_fov;
    out.right_eye_fov = profile_.default_right_fov;
    out.ipd_meters = profile_.default_ipd_meters;
    out.head.position = {0.0f, 1.65f, 0.0f};
    out.head.orientation = Quat::Identity();
    out.head.timestamp_ns = target_display_time_ns;
    out.head.pose_id = out.frame_index;
    out.head.valid = true;
    out.left_hand.type = profile_.default_controller;
    out.right_hand.type = profile_.default_controller;
    out.tracking_valid = true;
    return true;
}

bool DirectDisplayHmdBackend::SubmitStereoFrame(const StereoFrameSubmission& submission) {
    if (!initialized_) {
        return false;
    }
    (void)submission;
    submitted_frames_++;
    return true;
}

void DirectDisplayHmdBackend::TriggerHaptic(uint8_t hand, float amplitude, float frequency_hz,
                                            uint32_t duration_us) {
    (void)hand;
    (void)amplitude;
    (void)frequency_hz;
    (void)duration_us;
}

} // namespace primevr::hmd
