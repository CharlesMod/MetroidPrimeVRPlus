#include "atw_reprojector.hpp"

#include <algorithm>
#include <cmath>

namespace primevr::quest {

Quat QuatInverse(const Quat& q) noexcept {
    const Quat n = q.Normalized();
    return {-n.x, -n.y, -n.z, n.w};
}

Quat ComputeDeltaQuaternion(const Quat& rendered_pose, const Quat& latest_pose) noexcept {
    Quat delta = (latest_pose.Normalized() * QuatInverse(rendered_pose)).Normalized();
    if (delta.w < 0.0f) {
        delta = {-delta.x, -delta.y, -delta.z, -delta.w};
    }
    return delta;
}

Mat4 QuatToMat4(const Quat& q) noexcept {
    const Quat n = q.Normalized();
    const float xx = n.x * n.x;
    const float yy = n.y * n.y;
    const float zz = n.z * n.z;
    const float xy = n.x * n.y;
    const float xz = n.x * n.z;
    const float yz = n.y * n.z;
    const float wx = n.w * n.x;
    const float wy = n.w * n.y;
    const float wz = n.w * n.z;

    Mat4 out{};
    // Column 0
    out.At(0, 0) = 1.0f - 2.0f * (yy + zz);
    out.At(0, 1) = 2.0f * (xy + wz);
    out.At(0, 2) = 2.0f * (xz - wy);
    out.At(0, 3) = 0.0f;

    // Column 1
    out.At(1, 0) = 2.0f * (xy - wz);
    out.At(1, 1) = 1.0f - 2.0f * (xx + zz);
    out.At(1, 2) = 2.0f * (yz + wx);
    out.At(1, 3) = 0.0f;

    // Column 2
    out.At(2, 0) = 2.0f * (xz + wy);
    out.At(2, 1) = 2.0f * (yz - wx);
    out.At(2, 2) = 1.0f - 2.0f * (xx + yy);
    out.At(2, 3) = 0.0f;

    // Column 3
    out.At(3, 0) = 0.0f;
    out.At(3, 1) = 0.0f;
    out.At(3, 2) = 0.0f;
    out.At(3, 3) = 1.0f;

    return out;
}

Vec3 TransformVec3(const Mat4& m, const Vec3& v) noexcept {
    return {
        m.At(0, 0) * v.x + m.At(1, 0) * v.y + m.At(2, 0) * v.z,
        m.At(0, 1) * v.x + m.At(1, 1) * v.y + m.At(2, 1) * v.z,
        m.At(0, 2) * v.x + m.At(1, 2) * v.y + m.At(2, 2) * v.z,
    };
}

float AngularDeltaDegrees(const Quat& delta_q) noexcept {
    const Quat n = delta_q.Normalized();
    const float abs_w = std::clamp(std::fabs(n.w), 0.0f, 1.0f);
    const float rad = 2.0f * std::acos(abs_w);
    return rad * (180.0f / kPi);
}

AtwReprojector::AtwReprojector(size_t ring_capacity)
    : ring_(ring_capacity > 0 ? ring_capacity : kDefaultRingCapacity) {}

void AtwReprojector::RecordPose(uint64_t pose_id,
                                const Quat& orientation,
                                const Vec3& position,
                                uint64_t timestamp_ns) noexcept {
    AtwPoseRecord& slot = ring_[write_index_];
    slot.pose_id = pose_id;
    slot.timestamp_ns = timestamp_ns;
    slot.position = position;
    slot.orientation = orientation.Normalized();
    slot.valid = true;

    write_index_ = (write_index_ + 1) % ring_.size();
    if (stored_count_ < ring_.size()) {
        stored_count_++;
    }
}

void AtwReprojector::RecordPose(const Pose6DoF& pose) noexcept {
    if (!pose.valid) {
        return;
    }
    RecordPose(pose.pose_id, pose.orientation, pose.position, pose.timestamp_ns);
}

std::optional<AtwPoseRecord> AtwReprojector::FindPose(uint64_t pose_id) const noexcept {
    if (stored_count_ == 0) {
        return std::nullopt;
    }
    const size_t cap = ring_.size();
    // Search backwards from the most recently written entry for O(1)-typical hit latency.
    for (size_t offset = 1; offset <= stored_count_; ++offset) {
        const size_t idx = (write_index_ + cap - offset) % cap;
        const AtwPoseRecord& entry = ring_[idx];
        if (entry.valid && entry.pose_id == pose_id) {
            return entry;
        }
    }
    return std::nullopt;
}

AtwWarpResult AtwReprojector::ComputeReprojection(uint64_t rendered_pose_id,
                                                  const Quat& latest_head_pose) const noexcept {
    AtwWarpResult result{};
    result.rendered_pose_id = rendered_pose_id;
    result.latest_pose = latest_head_pose.Normalized();

    const auto record = FindPose(rendered_pose_id);
    if (!record.has_value()) {
        result.pose_found = false;
        result.rendered_pose = result.latest_pose;
        result.delta_q = Quat::Identity();
        result.reprojection_matrix = Mat4{};
        result.angular_delta_deg = 0.0f;
        return result;
    }

    result.pose_found = true;
    result.rendered_pose = record->orientation;
    result.delta_q = ComputeDeltaQuaternion(result.rendered_pose, result.latest_pose);
    result.reprojection_matrix = QuatToMat4(result.delta_q);
    result.angular_delta_deg = AngularDeltaDegrees(result.delta_q);
    return result;
}

void AtwReprojector::Clear() noexcept {
    for (auto& entry : ring_) {
        entry = AtwPoseRecord{};
    }
    write_index_ = 0;
    stored_count_ = 0;
}

} // namespace primevr::quest
