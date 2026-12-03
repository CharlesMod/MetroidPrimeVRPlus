#pragma once

#include "vr_core/pose_predictor.hpp"
#include "vr_core/vr_math.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace primevr::quest {

// Returns the inverse of a unit quaternion (normalizes input for numerical safety).
Quat QuatInverse(const Quat& q) noexcept;

// Computes the exact 3DoF rotational delta quaternion from rendered_pose to latest_pose:
//   delta_q = latest_pose * inverse(rendered_pose)
// Normalized with w >= 0 (shortest arc).
Quat ComputeDeltaQuaternion(const Quat& rendered_pose, const Quat& latest_pose) noexcept;

// Builds a column-major 4x4 homogeneous rotation matrix matching Quat::Rotate(v).
Mat4 QuatToMat4(const Quat& q) noexcept;

// Multiplies the upper-left 3x3 rotation block of a column-major Mat4 by a 3D vector.
Vec3 TransformVec3(const Mat4& m, const Vec3& v) noexcept;

// Returns the rotational angle magnitude in degrees of a unit delta quaternion.
float AngularDeltaDegrees(const Quat& delta_q) noexcept;

struct AtwPoseRecord {
    uint64_t pose_id = 0;
    uint64_t timestamp_ns = 0;
    Vec3 position{};
    Quat orientation = Quat::Identity();
    bool valid = false;
};

struct AtwWarpResult {
    bool pose_found = false;
    uint64_t rendered_pose_id = 0;
    Quat rendered_pose = Quat::Identity();
    Quat latest_pose = Quat::Identity();
    Quat delta_q = Quat::Identity();
    Mat4 reprojection_matrix{};
    float angular_delta_deg = 0.0f;
};

// On-device 0-lag Async Timewarp (ATW) reprojector.
// Maintains a fixed-size ring buffer of recent HMD poses keyed by pose_id
// (matching VideoFragmentHeader::pose_id) so that when a decoded stereo frame
// arrives, we compute the exact rotational delta between the rendered head pose
// and the latest display-time IMU pose.
class AtwReprojector {
public:
    static constexpr size_t kDefaultRingCapacity = 256;

    explicit AtwReprojector(size_t ring_capacity = kDefaultRingCapacity);

    void RecordPose(uint64_t pose_id,
                    const Quat& orientation,
                    const Vec3& position = {},
                    uint64_t timestamp_ns = 0) noexcept;

    void RecordPose(const Pose6DoF& pose) noexcept;

    std::optional<AtwPoseRecord> FindPose(uint64_t pose_id) const noexcept;

    // Computes delta_q = latest_head_pose * inverse(rendered_pose) and the
    // corresponding 4x4 homogeneous reprojection matrix for the ATW shader.
    // If rendered_pose_id is not found in the ring buffer, returns identity warp
    // with pose_found = false.
    AtwWarpResult ComputeReprojection(uint64_t rendered_pose_id,
                                      const Quat& latest_head_pose) const noexcept;

    void Clear() noexcept;

    size_t Capacity() const noexcept { return ring_.size(); }
    size_t StoredCount() const noexcept { return stored_count_; }

private:
    std::vector<AtwPoseRecord> ring_;
    size_t write_index_ = 0;
    size_t stored_count_ = 0;
};

} // namespace primevr::quest
