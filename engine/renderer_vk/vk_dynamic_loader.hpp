#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace primevr::vk {

// ---------------------------------------------------------------------------
// Minimal, zero-header-dependency Vulkan 1.4 C ABI definitions (x86_64 Linux)
// ---------------------------------------------------------------------------

using VkBool32 = uint32_t;
using VkFlags = uint32_t;
using VkDeviceSize = uint64_t;

struct VkInstance_T;
struct VkPhysicalDevice_T;
struct VkDevice_T;
struct VkQueue_T;

using VkInstance = VkInstance_T*;
using VkPhysicalDevice = VkPhysicalDevice_T*;
using VkDevice = VkDevice_T*;
using VkQueue = VkQueue_T*;

using PFN_vkVoidFunction = void (*)();

constexpr uint32_t kVkMaxPhysicalDeviceNameSize = 256;
constexpr uint32_t kVkUuidSize = 16;
constexpr uint32_t kVkMaxExtensionNameSize = 256;
constexpr uint32_t kVkQueueFamilyIgnored = ~0U;

constexpr uint32_t MakeApiVersion(uint32_t variant,
                                  uint32_t major,
                                  uint32_t minor,
                                  uint32_t patch) noexcept {
    return (variant << 29U) | (major << 22U) | (minor << 12U) | patch;
}

constexpr uint32_t ApiVersionMajor(uint32_t v) noexcept { return (v >> 22U) & 0x7FU; }
constexpr uint32_t ApiVersionMinor(uint32_t v) noexcept { return (v >> 12U) & 0x3FFU; }
constexpr uint32_t ApiVersionPatch(uint32_t v) noexcept { return v & 0xFFFU; }

constexpr uint32_t kVkApiVersion1_0 = MakeApiVersion(0, 1, 0, 0);
constexpr uint32_t kVkApiVersion1_3 = MakeApiVersion(0, 1, 3, 0);
constexpr uint32_t kVkApiVersion1_4 = MakeApiVersion(0, 1, 4, 0);

enum VkResult : int32_t {
    VK_SUCCESS = 0,
    VK_NOT_READY = 1,
    VK_TIMEOUT = 2,
    VK_INCOMPLETE = 5,
    VK_ERROR_OUT_OF_HOST_MEMORY = -1,
    VK_ERROR_OUT_OF_DEVICE_MEMORY = -2,
    VK_ERROR_INITIALIZATION_FAILED = -3,
    VK_ERROR_DEVICE_LOST = -4,
    VK_ERROR_LAYER_NOT_PRESENT = -6,
    VK_ERROR_EXTENSION_NOT_PRESENT = -7,
    VK_ERROR_FEATURE_NOT_PRESENT = -8,
    VK_ERROR_INCOMPATIBLE_DRIVER = -9,
};

enum VkStructureType : int32_t {
    VK_STRUCTURE_TYPE_APPLICATION_INFO = 0,
    VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO = 1,
    VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO = 2,
    VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO = 3,
};

enum VkPhysicalDeviceType : int32_t {
    VK_PHYSICAL_DEVICE_TYPE_OTHER = 0,
    VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU = 1,
    VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU = 2,
    VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU = 3,
    VK_PHYSICAL_DEVICE_TYPE_CPU = 4,
};

enum VkQueueFlagBits : uint32_t {
    VK_QUEUE_GRAPHICS_BIT = 0x00000001U,
    VK_QUEUE_COMPUTE_BIT = 0x00000002U,
    VK_QUEUE_TRANSFER_BIT = 0x00000004U,
    VK_QUEUE_SPARSE_BINDING_BIT = 0x00000008U,
    VK_QUEUE_PROTECTED_BIT = 0x00000010U,
    VK_QUEUE_VIDEO_DECODE_BIT_KHR = 0x00000020U,
    VK_QUEUE_VIDEO_ENCODE_BIT_KHR = 0x00000040U,
};

struct VkApplicationInfo {
    VkStructureType sType;
    const void* pNext;
    const char* pApplicationName;
    uint32_t applicationVersion;
    const char* pEngineName;
    uint32_t engineVersion;
    uint32_t apiVersion;
};

struct VkInstanceCreateInfo {
    VkStructureType sType;
    const void* pNext;
    VkFlags flags;
    const VkApplicationInfo* pApplicationInfo;
    uint32_t enabledLayerCount;
    const char* const* ppEnabledLayerNames;
    uint32_t enabledExtensionCount;
    const char* const* ppEnabledExtensionNames;
};

struct VkExtent3D {
    uint32_t width;
    uint32_t height;
    uint32_t depth;
};

struct VkQueueFamilyProperties {
    VkFlags queueFlags;
    uint32_t queueCount;
    uint32_t timestampValidBits;
    VkExtent3D minImageTransferGranularity;
};

struct VkExtensionProperties {
    char extensionName[kVkMaxExtensionNameSize];
    uint32_t specVersion;
};

// Exact C ABI prefix for VkPhysicalDeviceProperties with ample trailing storage
// for VkPhysicalDeviceLimits and VkPhysicalDeviceSparseProperties (~524 bytes).
struct VkPhysicalDeviceProperties {
    uint32_t apiVersion;
    uint32_t driverVersion;
    uint32_t vendorID;
    uint32_t deviceID;
    VkPhysicalDeviceType deviceType;
    char deviceName[kVkMaxPhysicalDeviceNameSize];
    uint8_t pipelineCacheUUID[kVkUuidSize];
    alignas(8) uint8_t limitsAndSparseStorage[1024];
};

struct VkDeviceQueueCreateInfo {
    VkStructureType sType;
    const void* pNext;
    VkFlags flags;
    uint32_t queueFamilyIndex;
    uint32_t queueCount;
    const float* pQueuePriorities;
};

struct VkDeviceCreateInfo {
    VkStructureType sType;
    const void* pNext;
    VkFlags flags;
    uint32_t queueCreateInfoCount;
    const VkDeviceQueueCreateInfo* pQueueCreateInfos;
    uint32_t enabledLayerCount;
    const char* const* ppEnabledLayerNames;
    uint32_t enabledExtensionCount;
    const char* const* ppEnabledExtensionNames;
    const void* pEnabledFeatures;
};

// Function pointer typedefs
using PFN_vkGetInstanceProcAddr = PFN_vkVoidFunction (*)(VkInstance, const char*);
using PFN_vkGetDeviceProcAddr = PFN_vkVoidFunction (*)(VkDevice, const char*);
using PFN_vkEnumerateInstanceVersion = VkResult (*)(uint32_t*);
using PFN_vkCreateInstance = VkResult (*)(const VkInstanceCreateInfo*, const void*, VkInstance*);
using PFN_vkDestroyInstance = void (*)(VkInstance, const void*);
using PFN_vkEnumeratePhysicalDevices = VkResult (*)(VkInstance, uint32_t*, VkPhysicalDevice*);
using PFN_vkGetPhysicalDeviceProperties = void (*)(VkPhysicalDevice, VkPhysicalDeviceProperties*);
using PFN_vkEnumerateDeviceExtensionProperties = VkResult (*)(VkPhysicalDevice,
                                                              const char*,
                                                              uint32_t*,
                                                              VkExtensionProperties*);
using PFN_vkGetPhysicalDeviceQueueFamilyProperties = void (*)(VkPhysicalDevice,
                                                              uint32_t*,
                                                              VkQueueFamilyProperties*);
using PFN_vkCreateDevice = VkResult (*)(VkPhysicalDevice,
                                        const VkDeviceCreateInfo*,
                                        const void*,
                                        VkDevice*);
using PFN_vkDestroyDevice = void (*)(VkDevice, const void*);
using PFN_vkGetDeviceQueue = void (*)(VkDevice, uint32_t, uint32_t, VkQueue*);
using PFN_vkDeviceWaitIdle = VkResult (*)(VkDevice);

// Target PrimeVR device extension names
constexpr const char* kExtMultiview = "VK_KHR_multiview";
constexpr const char* kExtFragmentShadingRate = "VK_KHR_fragment_shading_rate";
constexpr const char* kExtVideoQueue = "VK_KHR_video_queue";
constexpr const char* kExtVideoEncodeQueue = "VK_KHR_video_encode_queue";
constexpr const char* kExtVideoEncodeAv1 = "VK_KHR_video_encode_av1";
constexpr const char* kExtVideoEncodeH265 = "VK_KHR_video_encode_h265";
constexpr const char* kExtVideoEncodeIntraRefresh = "VK_KHR_video_encode_intra_refresh";
constexpr const char* kExtVideoEncodeQuantizationMap = "VK_KHR_video_encode_quantization_map";
constexpr const char* kExtExternalMemoryFd = "VK_KHR_external_memory_fd";
constexpr const char* kExtExternalMemoryDmaBuf = "VK_EXT_external_memory_dma_buf";

struct ExtensionSupport {
    bool multiview = false;
    bool fragment_shading_rate = false;
    bool video_queue = false;
    bool video_encode_queue = false;
    bool video_encode_av1 = false;
    bool video_encode_h265 = false;
    bool video_encode_intra_refresh = false;
    bool video_encode_quantization_map = false;
    bool external_memory_fd = false;
    bool external_memory_dma_buf = false;
};

struct PhysicalDeviceInfo {
    VkPhysicalDevice handle = nullptr;
    std::string device_name;
    uint32_t api_version = 0;
    uint32_t driver_version = 0;
    uint32_t vendor_id = 0;
    uint32_t device_id = 0;
    VkPhysicalDeviceType device_type = VK_PHYSICAL_DEVICE_TYPE_OTHER;

    uint32_t graphics_queue_family = kVkQueueFamilyIgnored;
    uint32_t compute_queue_family = kVkQueueFamilyIgnored;
    uint32_t video_encode_queue_family = kVkQueueFamilyIgnored;

    ExtensionSupport extensions{};
    std::vector<std::string> all_extension_names;
};

// Dynamic Vulkan 1.4 loader + RAII context managing libvulkan.so.1,
// VkInstance, selected VkPhysicalDevice, VkDevice, and Graphics + Video Encode queues.
class VulkanContext {
public:
    VulkanContext() = default;
    ~VulkanContext();

    VulkanContext(const VulkanContext&) = delete;
    VulkanContext& operator=(const VulkanContext&) = delete;

    // Loads libvulkan.so.1, creates a Vulkan 1.4 instance, enumerates physical devices,
    // selects the best discrete GPU (preferring NVIDIA / discrete over CPU llvmpipe),
    // probes all PrimeVR extensions and queue families, and creates a VkDevice with
    // both Graphics and Video Encode queues enabled (when available).
    bool Initialize(const char* app_name = "PrimeVR Engine",
                    std::string* out_error = nullptr);

    void Shutdown();

    bool IsInitialized() const noexcept { return device_ != nullptr; }
    uint32_t InstanceApiVersion() const noexcept { return instance_api_version_; }

    VkInstance Instance() const noexcept { return instance_; }
    VkPhysicalDevice PhysicalDevice() const noexcept { return selected_gpu_.handle; }
    VkDevice Device() const noexcept { return device_; }
    VkQueue GraphicsQueue() const noexcept { return graphics_queue_; }
    VkQueue VideoEncodeQueue() const noexcept { return video_encode_queue_; }

    const PhysicalDeviceInfo& SelectedGpu() const noexcept { return selected_gpu_; }
    const std::vector<PhysicalDeviceInfo>& EnumeratedGpus() const noexcept { return gpus_; }
    const std::vector<std::string>& EnabledDeviceExtensions() const noexcept {
        return enabled_extensions_;
    }

    // Lookup arbitrary instance or device Vulkan entry points dynamically.
    PFN_vkVoidFunction GetInstanceProcAddr(const char* name) const noexcept;
    PFN_vkVoidFunction GetDeviceProcAddr(const char* name) const noexcept;

    static std::string FormatApiVersion(uint32_t version);
    static const char* DeviceTypeName(VkPhysicalDeviceType type) noexcept;

private:
    bool LoadLibrary(std::string* out_error);
    bool CreateInstance(const char* app_name, std::string* out_error);
    bool EnumerateAndSelectGpu(std::string* out_error);
    bool CreateLogicalDevice(std::string* out_error);

    void* lib_handle_ = nullptr;
    uint32_t instance_api_version_ = kVkApiVersion1_0;

    VkInstance instance_ = nullptr;
    VkDevice device_ = nullptr;
    VkQueue graphics_queue_ = nullptr;
    VkQueue video_encode_queue_ = nullptr;

    std::vector<PhysicalDeviceInfo> gpus_;
    PhysicalDeviceInfo selected_gpu_{};
    std::vector<std::string> enabled_extensions_;

    // Loaded Vulkan entry points
    PFN_vkGetInstanceProcAddr vkGetInstanceProcAddr_ = nullptr;
    PFN_vkGetDeviceProcAddr vkGetDeviceProcAddr_ = nullptr;
    PFN_vkEnumerateInstanceVersion vkEnumerateInstanceVersion_ = nullptr;
    PFN_vkCreateInstance vkCreateInstance_ = nullptr;
    PFN_vkDestroyInstance vkDestroyInstance_ = nullptr;
    PFN_vkEnumeratePhysicalDevices vkEnumeratePhysicalDevices_ = nullptr;
    PFN_vkGetPhysicalDeviceProperties vkGetPhysicalDeviceProperties_ = nullptr;
    PFN_vkEnumerateDeviceExtensionProperties vkEnumerateDeviceExtensionProperties_ = nullptr;
    PFN_vkGetPhysicalDeviceQueueFamilyProperties vkGetPhysicalDeviceQueueFamilyProperties_ =
        nullptr;
    PFN_vkCreateDevice vkCreateDevice_ = nullptr;
    PFN_vkDestroyDevice vkDestroyDevice_ = nullptr;
    PFN_vkGetDeviceQueue vkGetDeviceQueue_ = nullptr;
    PFN_vkDeviceWaitIdle vkDeviceWaitIdle_ = nullptr;
};

} // namespace primevr::vk
