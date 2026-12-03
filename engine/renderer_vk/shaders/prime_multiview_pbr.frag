#version 460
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
    vec4 tev_tint;         // GameCube GX TEV constant/register tint multiplier
    vec4 pbr_factors;      // x: metallic_scale, y: roughness_scale, z: emissive_strength, w: scan_highlight
} u_obj;

// Hybrid HD/PBR material textures (Dolphin hash or Retro TXTR Asset ID + PBR companion maps)
layout(set = 1, binding = 0) uniform sampler2D u_albedo_map;
layout(set = 1, binding = 1) uniform sampler2D u_normal_map;
layout(set = 1, binding = 2) uniform sampler2D u_orm_map;      // R: AO, G: Roughness, B: Metallic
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
    // Combine HD albedo with GameCube GX TEV vertex color & constant tint
    vec3 base_color = albedo_sample.rgb * in_color.rgb * u_obj.tev_tint.rgb;
    float alpha = albedo_sample.a * in_color.a * u_obj.tev_tint.a;

    vec3 orm = texture(u_orm_map, in_uv).rgb;
    float ao = orm.r;
    float roughness = clamp(orm.g * u_obj.pbr_factors.y, 0.04, 1.0);
    float metallic = clamp(orm.b * u_obj.pbr_factors.x, 0.0, 1.0);

    // Perturb world normal via tangent-space normal map
    vec3 N = normalize(in_world_normal);
    vec3 T = normalize(in_world_tangent.xyz - N * dot(N, in_world_tangent.xyz));
    vec3 B = cross(N, T) * in_world_tangent.w;
    vec3 tangent_normal = texture(u_normal_map, in_uv).xyz * 2.0 - 1.0;
    vec3 n = normalize(mat3(T, B, N) * tangent_normal);

    vec3 eye_pos = u_camera.eye_world_pos[in_eye_index].xyz;
    vec3 v = normalize(eye_pos - in_world_pos);

    // Key directional light (to be replaced by PrimeDecomp room light-set UBO in Milestone 4)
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

    // Optional Metroid Prime Scan Visor Fresnel rim highlight
    float rim = pow(1.0 - max(dot(n, v), 0.0), 3.0) * u_obj.pbr_factors.w;
    vec3 scan_glow = vec3(0.15, 0.75, 1.0) * rim;

    vec3 color = ambient + direct_lo + emissive + scan_glow;
    out_frag_color = vec4(color, alpha);
}
