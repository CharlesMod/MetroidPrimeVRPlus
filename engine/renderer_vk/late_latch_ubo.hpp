#pragma once

#include "multiview_pbr_pipeline.hpp"

#include <array>
#include <atomic>
#include <cstdint>

namespace primevr::vk {

// Persistently mapped, host-coherent stereo camera UBO ring for GPU Late-Latching.
// Allows CPU command buffers to be recorded early, then overwrites the exact
// StereoCameraUBO slot with the freshest 1000 Hz HMD pose microseconds before vkQueueSubmit.
class LateLatchUboRing {
public:
    static constexpr size_t kSlots = 3;

    LateLatchUboRing() = default;

    // Binds external Vulkan mapped pointers (or uses internal aligned backing storage in headless/test mode).
    void BindMappedSlots(const std::array<StereoCameraUBO*, kSlots>& mapped_ptrs) noexcept;

    // Begins a frame slot and returns its index [0, kSlots-1].
    size_t AcquireSlot(uint64_t frame_index) noexcept;

    // Overwrites the slot with the latest StereoCameraUBO right before GPU submission.
    void Latch(size_t slot_index, const StereoCameraUBO& ubo, uint64_t pose_id) noexcept;

    const StereoCameraUBO& ReadSlot(size_t slot_index) const noexcept;
    uint64_t LastLatchedPoseId(size_t slot_index) const noexcept;
    uint64_t TotalLatches() const noexcept { return total_latches_.load(std::memory_order_relaxed); }

private:
    alignas(64) std::array<StereoCameraUBO, kSlots> local_backing_{};
    std::array<StereoCameraUBO*, kSlots> slot_ptrs_{
        &local_backing_[0], &local_backing_[1], &local_backing_[2]};
    std::array<std::atomic<uint64_t>, kSlots> slot_pose_ids_{0, 0, 0};
    std::atomic<uint64_t> total_latches_{0};
};

} // namespace primevr::vk
