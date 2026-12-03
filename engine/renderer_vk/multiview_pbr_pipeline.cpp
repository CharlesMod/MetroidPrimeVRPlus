#include "multiview_pbr_pipeline.hpp"

#include <algorithm>
#include <cmath>

namespace primevr::vk {

Mat4 MultiplyMat4(const Mat4& a, const Mat4& b) noexcept {
    Mat4 out{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                sum += a.At(k, row) * b.At(col, k);
            }
            out.At(col, row) = sum;
        }
    }
    return out;
}

Mat4 BuildViewMatrixFromPose(const Pose6DoF& eye_pose) noexcept {
    const Quat q = eye_pose.orientation.Normalized();
    const Vec3 right = q.Rotate({1.0f, 0.0f, 0.0f});
    const Vec3 up = q.Rotate({0.0f, 1.0f, 0.0f});
    const Vec3 back = q.Rotate({0.0f, 0.0f, 1.0f});
    const Vec3& p = eye_pose.position;

    Mat4 view{};
    view.At(0, 0) = right.x;
    view.At(1, 0) = right.y;
    view.At(2, 0) = right.z;
    view.At(3, 0) = -(right.x * p.x + right.y * p.y + right.z * p.z);

    view.At(0, 1) = up.x;
    view.At(1, 1) = up.y;
    view.At(2, 1) = up.z;
    view.At(3, 1) = -(up.x * p.x + up.y * p.y + up.z * p.z);

    view.At(0, 2) = back.x;
    view.At(1, 2) = back.y;
    view.At(2, 2) = back.z;
    view.At(3, 2) = -(back.x * p.x + back.y * p.y + back.z * p.z);

    view.At(0, 3) = 0.0f;
    view.At(1, 3) = 0.0f;
    view.At(2, 3) = 0.0f;
    view.At(3, 3) = 1.0f;
    return view;
}

StereoCameraUBO BuildStereoCameraUBO(const Pose6DoF& left_eye_pose,
                                     const Pose6DoF& right_eye_pose,
                                     const EyeFov& left_fov,
                                     const EyeFov& right_fov,
                                     float near_z,
                                     float far_z,
                                     float time_sec) noexcept {
    StereoCameraUBO ubo{};
    ubo.view[0] = BuildViewMatrixFromPose(left_eye_pose);
    ubo.view[1] = BuildViewMatrixFromPose(right_eye_pose);

    ubo.proj[0] = BuildReverseZAsymmetricProjection(left_fov, near_z, far_z);
    ubo.proj[1] = BuildReverseZAsymmetricProjection(right_fov, near_z, far_z);

    ubo.view_proj[0] = MultiplyMat4(ubo.proj[0], ubo.view[0]);
    ubo.view_proj[1] = MultiplyMat4(ubo.proj[1], ubo.view[1]);

    ubo.eye_world_pos[0] = {
        left_eye_pose.position.x, left_eye_pose.position.y, left_eye_pose.position.z, 1.0f};
    ubo.eye_world_pos[1] = {
        right_eye_pose.position.x, right_eye_pose.position.y, right_eye_pose.position.z, 1.0f};

    ubo.frame_params = {
        time_sec,
        near_z,
        far_z,
        static_cast<float>(left_eye_pose.pose_id & 0xFFFFFFULL),
    };
    return ubo;
}

FoveatedQpMap GenerateFoveatedQpMap(const FoveatedQpMapConfig& cfg) {
    FoveatedQpMap map{};
    if (cfg.frame_width == 0 || cfg.frame_height == 0 || cfg.block_size == 0) {
        return map;
    }

    map.block_size = cfg.block_size;
    map.map_width = (cfg.frame_width + cfg.block_size - 1U) / cfg.block_size;
    map.map_height = (cfg.frame_height + cfg.block_size - 1U) / cfg.block_size;
    map.qp_deltas.resize(static_cast<size_t>(map.map_width) * map.map_height, 0);

    const float inv_w = 1.0f / static_cast<float>(cfg.frame_width);
    const float inv_h = 1.0f / static_cast<float>(cfg.frame_height);
    const float aspect = static_cast<float>(cfg.frame_width) * inv_h;
    const float inner = std::max(0.0f, cfg.inner_radius);
    const float outer = std::max(inner + 1e-4f, cfg.outer_radius);
    const float inv_span = 1.0f / (outer - inner);

    const float min_qp = static_cast<float>(cfg.min_qp_delta);
    const float max_qp = static_cast<float>(cfg.max_qp_delta);

    for (uint32_t by = 0; by < map.map_height; ++by) {
        const float py = (static_cast<float>(by) + 0.5f) * static_cast<float>(cfg.block_size);
        const float v = std::clamp(py * inv_h, 0.0f, 1.0f);

        for (uint32_t bx = 0; bx < map.map_width; ++bx) {
            const float px = (static_cast<float>(bx) + 0.5f) * static_cast<float>(cfg.block_size);
            const float u = std::clamp(px * inv_w, 0.0f, 1.0f);

            float cx = 0.5f;
            float cy = 0.5f;
            if (cfg.side_by_side_stereo) {
                const bool left_eye = (u < 0.5f);
                cx = left_eye ? cfg.left_eye_center_u : cfg.right_eye_center_u;
                cy = left_eye ? cfg.left_eye_center_v : cfg.right_eye_center_v;
            }

            // Aspect-corrected radial distance normalized to frame height so the
            // pancake-lens sweet spot is circular in physical pixel space.
            const float dx = (u - cx) * aspect;
            const float dy = (v - cy);
            const float dist = std::sqrt(dx * dx + dy * dy);

            const float t = std::clamp((dist - inner) * inv_span, 0.0f, 1.0f);
            const float smooth = t * t * (3.0f - 2.0f * t);
            const long rounded = std::lround(min_qp + smooth * (max_qp - min_qp));
            const int clamped = std::clamp(static_cast<int>(rounded), -128, 127);

            map.qp_deltas[static_cast<size_t>(by) * map.map_width + bx] =
                static_cast<int8_t>(clamped);
        }
    }

    return map;
}

CyclicIntraRefreshPlanner::CyclicIntraRefreshPlanner(const IntraRefreshConfig& cfg) noexcept
    : frame_width_(std::max(1U, cfg.frame_width)),
      frame_height_(std::max(1U, cfg.frame_height)),
      block_size_(std::max(1U, cfg.block_size)),
      axis_(cfg.axis) {
    const uint32_t axis_extent =
        (axis_ == IntraRefreshAxis::Columns) ? frame_width_ : frame_height_;
    total_blocks_ = (axis_extent + block_size_ - 1U) / block_size_;
    cycle_duration_ = std::clamp(cfg.cycle_duration_frames, 1U, total_blocks_);
}

IntraRefreshRegion CyclicIntraRefreshPlanner::ComputeFrameRegion(
    uint64_t frame_index) const noexcept {
    const uint32_t cycle_idx = static_cast<uint32_t>(frame_index % cycle_duration_);

    // Exact integer partitioning of [0, total_blocks_) across cycle_duration_ frames
    // so every cycle covers 100% of the frame with zero gaps and zero overlap.
    const uint32_t start_block =
        static_cast<uint32_t>((static_cast<uint64_t>(cycle_idx) * total_blocks_) / cycle_duration_);
    const uint32_t end_block = static_cast<uint32_t>(
        (static_cast<uint64_t>(cycle_idx + 1U) * total_blocks_) / cycle_duration_);
    const uint32_t block_count = end_block - start_block;

    const uint32_t axis_extent =
        (axis_ == IntraRefreshAxis::Columns) ? frame_width_ : frame_height_;
    const uint32_t cross_extent =
        (axis_ == IntraRefreshAxis::Columns) ? frame_height_ : frame_width_;

    const uint32_t offset_px = std::min(start_block * block_size_, axis_extent);
    const uint32_t raw_extent_px = block_count * block_size_;
    const uint32_t extent_px = std::min(raw_extent_px, axis_extent - offset_px);

    IntraRefreshRegion region{};
    region.cycle_index = cycle_idx;
    region.cycle_duration = cycle_duration_;
    region.start_block = start_block;
    region.block_count = block_count;
    region.offset_px = offset_px;
    region.extent_px = extent_px;
    region.cross_extent_px = cross_extent;
    region.is_cycle_start = (cycle_idx == 0);
    region.is_cycle_end = (cycle_idx + 1U == cycle_duration_);
    return region;
}

std::string_view GetMultiviewVertexShaderGlsl() noexcept {
    static constexpr std::string_view kVert = R"GLSL(#version 460
#extension GL_EXT_multiview : require

layout(set = 0, binding = 0, std140) uniform StereoCameraUBO {
    mat4 view[2];
    mat4 proj[2];
    mat4 view_proj[2];
    vec4 eye_world_pos[2];
    vec4 foveation_params;
    vec4 frame_params;
} u_camera;

layout(push_constant) uniform ObjectPushConstants {
    mat4 model;
    vec4 tev_tint;
    vec4 pbr_factors;
} u_obj;

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec4 in_tangent;
layout(location = 3) in vec2 in_uv;
layout(location = 4) in vec4 in_color;

layout(location = 0) out vec3 out_world_pos;
layout(location = 1) out vec3 out_world_normal;
layout(location = 2) out vec4 out_world_tangent;
layout(location = 3) out vec2 out_uv;
layout(location = 4) out vec4 out_color;
layout(location = 5) out flat uint out_eye_index;

void main() {
    const uint eye = uint(gl_ViewIndex);
    vec4 world_pos = u_obj.model * vec4(in_position, 1.0);
    mat3 normal_mat = mat3(transpose(inverse(u_obj.model)));
    out_world_pos = world_pos.xyz;
    out_world_normal = normalize(normal_mat * in_normal);
    out_world_tangent = vec4(normalize(normal_mat * in_tangent.xyz), in_tangent.w);
    out_uv = in_uv;
    out_color = in_color;
    out_eye_index = eye;
    gl_Position = u_camera.view_proj[eye] * world_pos;
}
)GLSL";
    return kVert;
}

std::string_view GetMultiviewFragmentShaderGlsl() noexcept {
    static constexpr std::string_view kFrag = R"GLSL(#version 460
#extension GL_EXT_multiview : require

layout(set = 0, binding = 0, std140) uniform StereoCameraUBO {
    mat4 view[2];
    mat4 proj[2];
    mat4 view_proj[2];
    vec4 eye_world_pos[2];
    vec4 foveation_params;
    vec4 frame_params;
} u_camera;

layout(push_constant) uniform ObjectPushConstants {
    mat4 model;
    vec4 tev_tint;
    vec4 pbr_factors;
} u_obj;

layout(set = 1, binding = 0) uniform sampler2D u_albedo_map;
layout(set = 1, binding = 1) uniform sampler2D u_normal_map;
layout(set = 1, binding = 2) uniform sampler2D u_orm_map;
layout(set = 1, binding = 3) uniform sampler2D u_emissive_map;

layout(location = 0) in vec3 in_world_pos;
layout(location = 1) in vec3 in_world_normal;
layout(location = 2) in vec4 in_world_tangent;
layout(location = 3) in vec2 in_uv;
layout(location = 4) in vec4 in_color;
layout(location = 5) in flat uint in_eye_index;

layout(location = 0) out vec4 out_frag_color;

const float kPi = 3.14159265359;

float DistributionGGX(vec3 n, vec3 h, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float ndoth = max(dot(n, h), 0.0);
    float ndoth2 = ndoth * ndoth;
    float denom = (ndoth2 * (a2 - 1.0) + 1.0);
    return a2 / max(kPi * denom * denom, 1e-6);
}

float GeometrySchlickGGX(float ndotv, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) / 8.0;
    return ndotv / max(ndotv * (1.0 - k) + k, 1e-6);
}

float GeometrySmith(vec3 n, vec3 v, vec3 l, float roughness) {
    float ndotv = max(dot(n, v), 0.0);
    float ndotl = max(dot(n, l), 0.0);
    return GeometrySchlickGGX(ndotv, roughness) * GeometrySchlickGGX(ndotl, roughness);
}

vec3 FresnelSchlick(float cos_theta, vec3 f0) {
    return f0 + (1.0 - f0) * pow(clamp(1.0 - cos_theta, 0.0, 1.0), 5.0);
}

void main() {
    vec4 albedo_sample = texture(u_albedo_map, in_uv);
    vec3 base_color = albedo_sample.rgb * in_color.rgb * u_obj.tev_tint.rgb;
    float alpha = albedo_sample.a * in_color.a * u_obj.tev_tint.a;

    vec3 orm = texture(u_orm_map, in_uv).rgb;
    float ao = orm.r;
    float roughness = clamp(orm.g * u_obj.pbr_factors.y, 0.04, 1.0);
    float metallic = clamp(orm.b * u_obj.pbr_factors.x, 0.0, 1.0);

    vec3 N = normalize(in_world_normal);
    vec3 T = normalize(in_world_tangent.xyz - N * dot(N, in_world_tangent.xyz));
    vec3 B = cross(N, T) * in_world_tangent.w;
    vec3 tangent_normal = texture(u_normal_map, in_uv).xyz * 2.0 - 1.0;
    vec3 n = normalize(mat3(T, B, N) * tangent_normal);

    vec3 eye_pos = u_camera.eye_world_pos[in_eye_index].xyz;
    vec3 v = normalize(eye_pos - in_world_pos);
    vec3 l = normalize(vec3(0.45, 0.78, 0.42));
    vec3 h = normalize(v + l);
    vec3 radiance = vec3(2.4, 2.35, 2.25);

    vec3 f0 = mix(vec3(0.04), base_color, metallic);
    float ndf = DistributionGGX(n, h, roughness);
    float g = GeometrySmith(n, v, l, roughness);
    vec3 f = FresnelSchlick(max(dot(h, v), 0.0), f0);

    vec3 specular = (ndf * g * f) / max(4.0 * max(dot(n, v), 0.0) * max(dot(n, l), 0.0), 1e-4);
    vec3 kd = (vec3(1.0) - f) * (1.0 - metallic);
    float ndotl = max(dot(n, l), 0.0);

    vec3 direct_lo = (kd * base_color / kPi + specular) * radiance * ndotl;
    vec3 ambient = vec3(0.16, 0.19, 0.22) * base_color * ao;
    vec3 emissive = texture(u_emissive_map, in_uv).rgb * u_obj.pbr_factors.z;

    float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0) * u_obj.pbr_factors.w;
    vec3 scan_glow = vec3(0.15, 0.75, 1.0) * rim;

    out_frag_color = vec4(ambient + direct_lo + emissive + scan_glow, alpha);
}
)GLSL";
    return kFrag;
}

} // namespace primevr::vk
