#include "vk_dynamic_loader.hpp"
#include "../vr_core/platform_dynlib.hpp"

#include <algorithm>
#include <cstring>
#include <sstream>
#include <unordered_set>

namespace primevr::vk {

namespace {

template <typename Fn>
bool LoadDlSymbol(void* handle, const char* name, Fn& out_fn) noexcept {
    void* raw = primevr::platform::LoadDynSym(handle, name);
    if (!raw) {
        out_fn = nullptr;
        return false;
    }
    static_assert(sizeof(Fn) == sizeof(void*), "Function pointer size mismatch");
    std::memcpy(&out_fn, &raw, sizeof(Fn));
    return true;
}

template <typename Fn>
bool LoadInstanceProc(PFN_vkGetInstanceProcAddr getter,
                      VkInstance instance,
                      const char* name,
                      Fn& out_fn) noexcept {
    PFN_vkVoidFunction fn = getter ? getter(instance, name) : nullptr;
    out_fn = reinterpret_cast<Fn>(fn);
    return out_fn != nullptr;
}

template <typename Fn>
bool LoadDeviceProc(PFN_vkGetDeviceProcAddr getter,
                    VkDevice device,
                    const char* name,
                    Fn& out_fn) noexcept {
    PFN_vkVoidFunction fn = getter ? getter(device, name) : nullptr;
    out_fn = reinterpret_cast<Fn>(fn);
    return out_fn != nullptr;
}

int ScorePhysicalDevice(const PhysicalDeviceInfo& gpu) noexcept {
    int score = 0;
    switch (gpu.device_type) {
        case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
            score += 10000;
            break;
        case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
            score += 4000;
            break;
        case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU:
            score += 1000;
            break;
        case VK_PHYSICAL_DEVICE_TYPE_CPU:
            score += 100;
            break;
        default:
            score += 50;
            break;
    }

    // Prefer NVIDIA discrete GPUs (vendor 0x10DE) when multiple discrete GPUs exist
    if (gpu.vendor_id == 0x10DE && gpu.device_type == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
        score += 2000;
    }
    if (gpu.graphics_queue_family != kVkQueueFamilyIgnored) {
        score += 1000;
    }
    if (gpu.video_encode_queue_family != kVkQueueFamilyIgnored) {
        score += 1500;
    }
    if (gpu.extensions.multiview) {
        score += 200;
    }
    if (gpu.extensions.fragment_shading_rate) {
        score += 200;
    }
    if (gpu.extensions.video_encode_av1) {
        score += 500;
    }
    if (gpu.extensions.video_encode_h265) {
        score += 300;
    }
    if (gpu.extensions.video_encode_intra_refresh) {
        score += 300;
    }
    if (gpu.extensions.video_encode_quantization_map) {
        score += 300;
    }
    return score;
}

} // namespace

VulkanContext::~VulkanContext() {
    Shutdown();
}

std::string VulkanContext::FormatApiVersion(uint32_t version) {
    std::ostringstream oss;
    oss << ApiVersionMajor(version) << '.' << ApiVersionMinor(version) << '.'
        << ApiVersionPatch(version);
    return oss.str();
}

const char* VulkanContext::DeviceTypeName(VkPhysicalDeviceType type) noexcept {
    switch (type) {
        case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
            return "Integrated GPU";
        case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
            return "Discrete GPU";
        case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU:
            return "Virtual GPU";
        case VK_PHYSICAL_DEVICE_TYPE_CPU:
            return "CPU (Software)";
        default:
            return "Other";
    }
}

PFN_vkVoidFunction VulkanContext::GetInstanceProcAddr(const char* name) const noexcept {
    if (!vkGetInstanceProcAddr_ || !name) {
        return nullptr;
    }
    return vkGetInstanceProcAddr_(instance_, name);
}

PFN_vkVoidFunction VulkanContext::GetDeviceProcAddr(const char* name) const noexcept {
    if (!vkGetDeviceProcAddr_ || !device_ || !name) {
        return nullptr;
    }
    return vkGetDeviceProcAddr_(device_, name);
}

bool VulkanContext::Initialize(const char* app_name, std::string* out_error) {
    Shutdown();

    if (!LoadLibrary(out_error)) {
        Shutdown();
        return false;
    }
    if (!CreateInstance(app_name ? app_name : "PrimeVR Engine", out_error)) {
        Shutdown();
        return false;
    }
    if (!EnumerateAndSelectGpu(out_error)) {
        Shutdown();
        return false;
    }
    if (!CreateLogicalDevice(out_error)) {
        Shutdown();
        return false;
    }
    return true;
}

void VulkanContext::Shutdown() {
    if (device_ && vkDeviceWaitIdle_) {
        vkDeviceWaitIdle_(device_);
    }
    if (device_ && vkDestroyDevice_) {
        vkDestroyDevice_(device_, nullptr);
    }
    device_ = nullptr;
    graphics_queue_ = nullptr;
    video_encode_queue_ = nullptr;
    enabled_extensions_.clear();

    if (instance_ && vkDestroyInstance_) {
        vkDestroyInstance_(instance_, nullptr);
    }
    instance_ = nullptr;

    gpus_.clear();
    selected_gpu_ = {};

    vkGetInstanceProcAddr_ = nullptr;
    vkGetDeviceProcAddr_ = nullptr;
    vkEnumerateInstanceVersion_ = nullptr;
    vkCreateInstance_ = nullptr;
    vkDestroyInstance_ = nullptr;
    vkEnumeratePhysicalDevices_ = nullptr;
    vkGetPhysicalDeviceProperties_ = nullptr;
    vkEnumerateDeviceExtensionProperties_ = nullptr;
    vkGetPhysicalDeviceQueueFamilyProperties_ = nullptr;
    vkCreateDevice_ = nullptr;
    vkDestroyDevice_ = nullptr;
    vkGetDeviceQueue_ = nullptr;
    vkDeviceWaitIdle_ = nullptr;

    if (lib_handle_) {
        primevr::platform::CloseDynLib(lib_handle_);
        lib_handle_ = nullptr;
    }
}

bool VulkanContext::LoadLibrary(std::string* out_error) {
#ifdef _WIN32
    constexpr const char* kCandidates[] = {
        "vulkan-1.dll",
    };
#else
    constexpr const char* kCandidates[] = {
        "libvulkan.so.1",
        "/usr/lib64/libvulkan.so.1",
        "libvulkan.so",
    };
#endif

    for (const char* path : kCandidates) {
        lib_handle_ = primevr::platform::OpenDynLib(path);
        if (lib_handle_) {
            break;
        }
    }

    if (!lib_handle_) {
        if (out_error) {
            *out_error = std::string("Failed to load Vulkan runtime library (") +
                         primevr::platform::VulkanLibraryName() + ")";
        }
        return false;
    }

    if (!LoadDlSymbol(lib_handle_, "vkGetInstanceProcAddr", vkGetInstanceProcAddr_)) {
        if (out_error) {
            *out_error = "Failed to resolve vkGetInstanceProcAddr from Vulkan runtime";
        }
        return false;
    }

    // Global (pre-instance) entry points
    LoadInstanceProc(
        vkGetInstanceProcAddr_, nullptr, "vkEnumerateInstanceVersion", vkEnumerateInstanceVersion_);
    if (!LoadInstanceProc(
            vkGetInstanceProcAddr_, nullptr, "vkCreateInstance", vkCreateInstance_)) {
        if (out_error) {
            *out_error = "Failed to resolve vkCreateInstance";
        }
        return false;
    }

    instance_api_version_ = kVkApiVersion1_0;
    if (vkEnumerateInstanceVersion_) {
        uint32_t queried = 0;
        if (vkEnumerateInstanceVersion_(&queried) == VK_SUCCESS) {
            instance_api_version_ = queried;
        }
    }
    return true;
}

bool VulkanContext::CreateInstance(const char* app_name, std::string* out_error) {
    const uint32_t target_api =
        (instance_api_version_ >= kVkApiVersion1_4) ? kVkApiVersion1_4 : instance_api_version_;

    VkApplicationInfo app_info{};
    app_info.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    app_info.pNext = nullptr;
    app_info.pApplicationName = app_name;
    app_info.applicationVersion = MakeApiVersion(0, 0, 1, 0);
    app_info.pEngineName = "PrimeVR Engine";
    app_info.engineVersion = MakeApiVersion(0, 0, 1, 0);
    app_info.apiVersion = target_api;

    VkInstanceCreateInfo create_info{};
    create_info.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    create_info.pNext = nullptr;
    create_info.flags = 0;
    create_info.pApplicationInfo = &app_info;
    create_info.enabledLayerCount = 0;
    create_info.ppEnabledLayerNames = nullptr;
    create_info.enabledExtensionCount = 0;
    create_info.ppEnabledExtensionNames = nullptr;

    const VkResult res = vkCreateInstance_(&create_info, nullptr, &instance_);
    if (res != VK_SUCCESS || !instance_) {
        if (out_error) {
            *out_error = "vkCreateInstance failed with VkResult=" + std::to_string(res);
        }
        return false;
    }

    const bool ok =
        LoadInstanceProc(vkGetInstanceProcAddr_, instance_, "vkDestroyInstance", vkDestroyInstance_) &&
        LoadInstanceProc(vkGetInstanceProcAddr_,
                         instance_,
                         "vkEnumeratePhysicalDevices",
                         vkEnumeratePhysicalDevices_) &&
        LoadInstanceProc(vkGetInstanceProcAddr_,
                         instance_,
                         "vkGetPhysicalDeviceProperties",
                         vkGetPhysicalDeviceProperties_) &&
        LoadInstanceProc(vkGetInstanceProcAddr_,
                         instance_,
                         "vkEnumerateDeviceExtensionProperties",
                         vkEnumerateDeviceExtensionProperties_) &&
        LoadInstanceProc(vkGetInstanceProcAddr_,
                         instance_,
                         "vkGetPhysicalDeviceQueueFamilyProperties",
                         vkGetPhysicalDeviceQueueFamilyProperties_) &&
        LoadInstanceProc(vkGetInstanceProcAddr_, instance_, "vkCreateDevice", vkCreateDevice_) &&
        LoadInstanceProc(
            vkGetInstanceProcAddr_, instance_, "vkGetDeviceProcAddr", vkGetDeviceProcAddr_);

    if (!ok) {
        if (out_error) {
            *out_error = "Failed to load one or more core Vulkan instance entry points";
        }
        return false;
    }
    return true;
}

bool VulkanContext::EnumerateAndSelectGpu(std::string* out_error) {
    uint32_t device_count = 0;
    VkResult res = vkEnumeratePhysicalDevices_(instance_, &device_count, nullptr);
    if (res != VK_SUCCESS || device_count == 0) {
        if (out_error) {
            *out_error = "No Vulkan physical devices found (VkResult=" + std::to_string(res) + ")";
        }
        return false;
    }

    std::vector<VkPhysicalDevice> handles(device_count, nullptr);
    res = vkEnumeratePhysicalDevices_(instance_, &device_count, handles.data());
    if (res != VK_SUCCESS && res != VK_INCOMPLETE) {
        if (out_error) {
            *out_error =
                "vkEnumeratePhysicalDevices failed with VkResult=" + std::to_string(res);
        }
        return false;
    }
    handles.resize(device_count);

    gpus_.clear();
    gpus_.reserve(device_count);

    for (VkPhysicalDevice phys : handles) {
        PhysicalDeviceInfo info{};
        info.handle = phys;

        VkPhysicalDeviceProperties props{};
        vkGetPhysicalDeviceProperties_(phys, &props);
        props.deviceName[kVkMaxPhysicalDeviceNameSize - 1] = '\0';

        info.device_name = props.deviceName;
        info.api_version = props.apiVersion;
        info.driver_version = props.driverVersion;
        info.vendor_id = props.vendorID;
        info.device_id = props.deviceID;
        info.device_type = props.deviceType;

        // Enumerate queue families
        uint32_t qf_count = 0;
        vkGetPhysicalDeviceQueueFamilyProperties_(phys, &qf_count, nullptr);
        std::vector<VkQueueFamilyProperties> qf_props(qf_count);
        if (qf_count > 0) {
            vkGetPhysicalDeviceQueueFamilyProperties_(phys, &qf_count, qf_props.data());
        }

        for (uint32_t i = 0; i < qf_count; ++i) {
            const VkFlags flags = qf_props[i].queueFlags;
            if (qf_props[i].queueCount == 0) {
                continue;
            }
            if ((flags & VK_QUEUE_GRAPHICS_BIT) &&
                info.graphics_queue_family == kVkQueueFamilyIgnored) {
                info.graphics_queue_family = i;
            }
            if ((flags & VK_QUEUE_COMPUTE_BIT) &&
                info.compute_queue_family == kVkQueueFamilyIgnored) {
                info.compute_queue_family = i;
            }
            if ((flags & VK_QUEUE_VIDEO_ENCODE_BIT_KHR) &&
                info.video_encode_queue_family == kVkQueueFamilyIgnored) {
                info.video_encode_queue_family = i;
            }
        }

        // Enumerate device extensions
        uint32_t ext_count = 0;
        if (vkEnumerateDeviceExtensionProperties_(phys, nullptr, &ext_count, nullptr) ==
                VK_SUCCESS &&
            ext_count > 0) {
            std::vector<VkExtensionProperties> ext_props(ext_count);
            if (vkEnumerateDeviceExtensionProperties_(phys, nullptr, &ext_count, ext_props.data()) ==
                VK_SUCCESS) {
                std::unordered_set<std::string> ext_set;
                ext_set.reserve(ext_count);
                info.all_extension_names.reserve(ext_count);
                for (const auto& ep : ext_props) {
                    std::string name(ep.extensionName,
                                     strnlen(ep.extensionName, kVkMaxExtensionNameSize));
                    ext_set.insert(name);
                    info.all_extension_names.push_back(std::move(name));
                }

                info.extensions.multiview = ext_set.count(kExtMultiview) > 0;
                info.extensions.fragment_shading_rate = ext_set.count(kExtFragmentShadingRate) > 0;
                info.extensions.video_queue = ext_set.count(kExtVideoQueue) > 0;
                info.extensions.video_encode_queue = ext_set.count(kExtVideoEncodeQueue) > 0;
                info.extensions.video_encode_av1 = ext_set.count(kExtVideoEncodeAv1) > 0;
                info.extensions.video_encode_h265 = ext_set.count(kExtVideoEncodeH265) > 0;
                info.extensions.video_encode_intra_refresh =
                    ext_set.count(kExtVideoEncodeIntraRefresh) > 0;
                info.extensions.video_encode_quantization_map =
                    ext_set.count(kExtVideoEncodeQuantizationMap) > 0;
                info.extensions.external_memory_fd = ext_set.count(kExtExternalMemoryFd) > 0;
                info.extensions.external_memory_dma_buf =
                    ext_set.count(kExtExternalMemoryDmaBuf) > 0;
            }
        }

        gpus_.push_back(std::move(info));
    }

    auto best_it = std::max_element(
        gpus_.begin(), gpus_.end(), [](const PhysicalDeviceInfo& a, const PhysicalDeviceInfo& b) {
            return ScorePhysicalDevice(a) < ScorePhysicalDevice(b);
        });

    if (best_it == gpus_.end() || best_it->graphics_queue_family == kVkQueueFamilyIgnored) {
        if (out_error) {
            *out_error = "No Vulkan physical device with a Graphics queue family was found";
        }
        return false;
    }

    selected_gpu_ = *best_it;
    return true;
}

bool VulkanContext::CreateLogicalDevice(std::string* out_error) {
    const float queue_priority = 1.0f;
    std::vector<VkDeviceQueueCreateInfo> queue_infos;

    VkDeviceQueueCreateInfo gfx_queue_info{};
    gfx_queue_info.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    gfx_queue_info.pNext = nullptr;
    gfx_queue_info.flags = 0;
    gfx_queue_info.queueFamilyIndex = selected_gpu_.graphics_queue_family;
    gfx_queue_info.queueCount = 1;
    gfx_queue_info.pQueuePriorities = &queue_priority;
    queue_infos.push_back(gfx_queue_info);

    const bool has_distinct_encode_family =
        selected_gpu_.video_encode_queue_family != kVkQueueFamilyIgnored &&
        selected_gpu_.video_encode_queue_family != selected_gpu_.graphics_queue_family;

    if (has_distinct_encode_family) {
        VkDeviceQueueCreateInfo enc_queue_info{};
        enc_queue_info.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
        enc_queue_info.pNext = nullptr;
        enc_queue_info.flags = 0;
        enc_queue_info.queueFamilyIndex = selected_gpu_.video_encode_queue_family;
        enc_queue_info.queueCount = 1;
        enc_queue_info.pQueuePriorities = &queue_priority;
        queue_infos.push_back(enc_queue_info);
    }

    // Enable all available PrimeVR target extensions along with their dependencies.
    enabled_extensions_.clear();
    std::vector<const char*> ext_ptrs;
    auto try_enable = [&](bool supported, const char* name) {
        if (supported) {
            enabled_extensions_.emplace_back(name);
            ext_ptrs.push_back(name);
        }
    };

    const auto& exts = selected_gpu_.extensions;
    try_enable(exts.multiview, kExtMultiview);
    try_enable(exts.fragment_shading_rate, kExtFragmentShadingRate);

    if (exts.video_queue && exts.video_encode_queue) {
        try_enable(true, kExtVideoQueue);
        try_enable(true, kExtVideoEncodeQueue);
        try_enable(exts.video_encode_av1, kExtVideoEncodeAv1);
        try_enable(exts.video_encode_h265, kExtVideoEncodeH265);
        try_enable(exts.video_encode_intra_refresh, kExtVideoEncodeIntraRefresh);
        try_enable(exts.video_encode_quantization_map, kExtVideoEncodeQuantizationMap);
    }

    if (exts.external_memory_fd && exts.external_memory_dma_buf) {
        try_enable(true, kExtExternalMemoryFd);
        try_enable(true, kExtExternalMemoryDmaBuf);
    }

    VkDeviceCreateInfo dev_info{};
    dev_info.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    dev_info.pNext = nullptr;
    dev_info.flags = 0;
    dev_info.queueCreateInfoCount = static_cast<uint32_t>(queue_infos.size());
    dev_info.pQueueCreateInfos = queue_infos.data();
    dev_info.enabledLayerCount = 0;
    dev_info.ppEnabledLayerNames = nullptr;
    dev_info.enabledExtensionCount = static_cast<uint32_t>(ext_ptrs.size());
    dev_info.ppEnabledExtensionNames = ext_ptrs.empty() ? nullptr : ext_ptrs.data();
    dev_info.pEnabledFeatures = nullptr;

    const VkResult res = vkCreateDevice_(selected_gpu_.handle, &dev_info, nullptr, &device_);
    if (res != VK_SUCCESS || !device_) {
        if (out_error) {
            *out_error = "vkCreateDevice failed with VkResult=" + std::to_string(res);
        }
        return false;
    }

    const bool ok =
        LoadDeviceProc(vkGetDeviceProcAddr_, device_, "vkDestroyDevice", vkDestroyDevice_) &&
        LoadDeviceProc(vkGetDeviceProcAddr_, device_, "vkGetDeviceQueue", vkGetDeviceQueue_) &&
        LoadDeviceProc(vkGetDeviceProcAddr_, device_, "vkDeviceWaitIdle", vkDeviceWaitIdle_);

    if (!ok) {
        if (out_error) {
            *out_error = "Failed to load core Vulkan device entry points";
        }
        return false;
    }

    vkGetDeviceQueue_(device_, selected_gpu_.graphics_queue_family, 0, &graphics_queue_);
    if (selected_gpu_.video_encode_queue_family != kVkQueueFamilyIgnored) {
        vkGetDeviceQueue_(device_, selected_gpu_.video_encode_queue_family, 0, &video_encode_queue_);
    }

    return graphics_queue_ != nullptr;
}

} // namespace primevr::vk
