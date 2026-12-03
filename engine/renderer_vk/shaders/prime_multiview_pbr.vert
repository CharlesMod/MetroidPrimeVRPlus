#version 460
#extension GL_EXT_multiview : require

// Single-pass stereo camera uniform buffer (std140 layout matching primevr::vk::StereoCameraUBO).
layout(set = 0, binding = 0, std140) uniform StereoCameraUBO {
    mat4 view[2];
    mat4 proj[2];
    mat4 view_proj[2];
    vec4 eye_world_pos[2];
    vec4 foveation_params; // x: left center U, y: right center U, z: inner radius, w: outer radius
    vec4 frame_params;     // x: time_sec, y: near_z, z: far_z, w: pose_id_low24
} u_camera;

layout(push_constant) uniform ObjectPushConstants {
    mat4 model;
    vec4 tev_tint;         // GameCube GX TEV constant/register tint multiplier
    vec4 pbr_factors;      // x: metallic_scale, y: roughness_scale, z: emissive_strength, w: scan_highlight
} u_obj;

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec4 in_tangent; // xyz = tangent, w = bitangent sign
layout(location = 3) in vec2 in_uv;
layout(location = 4) in vec4 in_color;   // GameCube GX TEV vertex color/lighting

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
