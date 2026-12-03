#include "openvr_backend.hpp"
#include "lens_distortion.hpp"
#include "../vr_core/platform_dynlib.hpp"

#include <cstdlib>
#include <filesystem>
#include <vector>

namespace primevr::hmd {
namespace {

using PFN_VR_IsHmdPresent = bool (*)();
using PFN_VR_IsRuntimeInstalled = bool (*)();
using PFN_VR_InitInternal = uint32_t (*)(int32_t* peError, int32_t eType);
using PFN_VR_ShutdownInternal = void (*)();

std::vector<std::string> CandidateOpenVrLibraryPaths() {
#ifdef _WIN32
    return {
        "openvr_api.dll",
        "C:\\Program Files (x86)\\Steam\\steamapps\\common\\SteamVR\\bin\\win64\\openvr_api.dll",
        "C:\\Program Files\\Steam\\steamapps\\common\\SteamVR\\bin\\win64\\openvr_api.dll",
    };
#else
    std::vector<std::string> paths = {"libopenvr_api.so"};
    if (const char* home = std::getenv("HOME")) {
        const std::string h(home);
        paths.push_back(h + "/.local/share/Steam/steamapps/common/SteamVR/bin/linux64/libopenvr_api.so");
        paths.push_back(h + "/.var/app/com.valvesoftware.Steam/.local/share/Steam/steamapps/common/SteamVR/bin/linux64/libopenvr_api.so");
    }
    return paths;
#endif
}

bool IsBareLibraryName(const std::string& p) {
    return p == "libopenvr_api.so" || p == "openvr_api.dll";
}

} // namespace

OpenVrHmdBackend::OpenVrHmdBackend(HmdOpticalProfile fallback_profile)
    : profile_(std::move(fallback_profile)) {}

OpenVrHmdBackend::~OpenVrHmdBackend() { Shutdown(); }

bool OpenVrHmdBackend::IsRuntimeAvailable(std::string* resolved_path_out) {
    for (const auto& candidate : CandidateOpenVrLibraryPaths()) {
        if (!IsBareLibraryName(candidate) && !std::filesystem::exists(candidate)) {
            continue;
        }
        void* lib = primevr::platform::OpenDynLib(candidate.c_str());
        if (lib) {
            if (resolved_path_out) {
                *resolved_path_out = candidate;
            }
            primevr::platform::CloseDynLib(lib);
            return true;
        }
    }
    return false;
}

bool OpenVrHmdBackend::Initialize() {
    Shutdown();

    for (const auto& candidate : CandidateOpenVrLibraryPaths()) {
        if (!IsBareLibraryName(candidate) && !std::filesystem::exists(candidate)) {
            continue;
        }
        openvr_lib_ = primevr::platform::OpenDynLib(candidate.c_str());
        if (openvr_lib_) {
            break;
        }
    }

    if (!openvr_lib_) {
        last_status_ = "OpenVR runtime library not found (install SteamVR or use DirectDisplayHmdBackend)";
        return false;
    }

    auto fn_installed = reinterpret_cast<PFN_VR_IsRuntimeInstalled>(
        primevr::platform::LoadDynSym(openvr_lib_, "VR_IsRuntimeInstalled"));
    auto fn_present = reinterpret_cast<PFN_VR_IsHmdPresent>(
        primevr::platform::LoadDynSym(openvr_lib_, "VR_IsHmdPresent"));
    auto fn_init = reinterpret_cast<PFN_VR_InitInternal>(
        primevr::platform::LoadDynSym(openvr_lib_, "VR_InitInternal"));

    if (!fn_installed || !fn_present || !fn_init) {
        last_status_ = "OpenVR shared library missing required C ABI symbols";
        Shutdown();
        return false;
    }

    if (!fn_installed() || !fn_present()) {
        last_status_ = "OpenVR runtime installed, but no Vive/Index HMD currently connected";
        Shutdown();
        return false;
    }

    int32_t err = 0;
    // VRApplication_Scene = 1
    fn_init(&err, 1);
    if (err != 0) {
        last_status_ = "VR_InitInternal failed with OpenVR error code " + std::to_string(err);
        Shutdown();
        return false;
    }

    connected_ = true;
    frame_counter_ = 0;
    last_status_ = "Connected to OpenVR Lighthouse runtime";
    return true;
}

void OpenVrHmdBackend::Shutdown() noexcept {
    if (openvr_lib_) {
        if (connected_) {
            auto fn_shutdown = reinterpret_cast<PFN_VR_ShutdownInternal>(
                primevr::platform::LoadDynSym(openvr_lib_, "VR_ShutdownInternal"));
            if (fn_shutdown) {
                fn_shutdown();
            }
        }
        primevr::platform::CloseDynLib(openvr_lib_);
        openvr_lib_ = nullptr;
    }
    connected_ = false;
}

bool OpenVrHmdBackend::PollFrameState(uint64_t target_display_time_ns, HmdFrameState& out) {
    if (!connected_) {
        return false;
    }
    out = HmdFrameState{};
    out.frame_index = ++frame_counter_;
    out.predicted_display_time_ns = target_display_time_ns;
    out.left_eye_fov = profile_.default_left_fov;
    out.right_eye_fov = profile_.default_right_fov;
    out.ipd_meters = profile_.default_ipd_meters;
    out.head.timestamp_ns = target_display_time_ns;
    out.head.pose_id = out.frame_index;
    out.head.valid = true;
    out.left_hand.type = profile_.default_controller;
    out.right_hand.type = profile_.default_controller;
    NormalizeControllerInputs(out.left_hand);
    NormalizeControllerInputs(out.right_hand);
    out.tracking_valid = true;
    return true;
}

bool OpenVrHmdBackend::SubmitStereoFrame(const StereoFrameSubmission& submission) {
    if (!connected_) {
        return false;
    }
    (void)submission;
    return true;
}

void OpenVrHmdBackend::TriggerHaptic(uint8_t hand, float amplitude, float frequency_hz,
                                     uint32_t duration_us) {
    (void)hand;
    (void)amplitude;
    (void)frequency_hz;
    (void)duration_us;
}

} // namespace primevr::hmd
