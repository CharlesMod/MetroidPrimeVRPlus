#include "late_latch_ubo.hpp"

#include <cstring>

namespace primevr::vk {

void LateLatchUboRing::BindMappedSlots(
    const std::array<StereoCameraUBO*, kSlots>& mapped_ptrs) noexcept {
    for (size_t i = 0; i < kSlots; ++i) {
        slot_ptrs_[i] = mapped_ptrs[i] ? mapped_ptrs[i] : &local_backing_[i];
    }
}

size_t LateLatchUboRing::AcquireSlot(uint64_t frame_index) noexcept {
    return static_cast<size_t>(frame_index % kSlots);
}

void LateLatchUboRing::Latch(size_t slot_index,
                             const StereoCameraUBO& ubo,
                             uint64_t pose_id) noexcept {
    const size_t idx = slot_index % kSlots;
    std::memcpy(slot_ptrs_[idx], &ubo, sizeof(StereoCameraUBO));
    slot_pose_ids_[idx].store(pose_id, std::memory_order_release);
    total_latches_.fetch_add(1, std::memory_order_relaxed);
}

const StereoCameraUBO& LateLatchUboRing::ReadSlot(size_t slot_index) const noexcept {
    return *slot_ptrs_[slot_index % kSlots];
}

uint64_t LateLatchUboRing::LastLatchedPoseId(size_t slot_index) const noexcept {
    return slot_pose_ids_[slot_index % kSlots].load(std::memory_order_acquire);
}

} // namespace primevr::vk
