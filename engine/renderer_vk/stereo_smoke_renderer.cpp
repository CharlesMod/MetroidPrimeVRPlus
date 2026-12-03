#include "stereo_smoke_renderer.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <thread>
#include <vector>

namespace primevr::vk {
namespace {

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;
};

struct Vec4 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 0.0f;
};

inline float Dot(const Vec3& a, const Vec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 Cross(const Vec3& a, const Vec3& b) noexcept {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

inline Vec3 Normalize(const Vec3& v) noexcept {
    const float len_sq = v.LengthSq();
    if (len_sq <= 1e-12f) {
        return {0.0f, 0.0f, 1.0f};
    }
    const float inv = 1.0f / std::sqrt(len_sq);
    return {v.x * inv, v.y * inv, v.z * inv};
}

inline Vec3 Mul(const Vec3& a, const Vec3& b) noexcept {
    return {a.x * b.x, a.y * b.y, a.z * b.z};
}

inline Vec3 Lerp(const Vec3& a, const Vec3& b, float t) noexcept {
    return a * (1.0f - t) + b * t;
}

inline float Clamp01(float v) noexcept {
    return std::clamp(v, 0.0f, 1.0f);
}

inline float SmoothStep(float e0, float e1, float x) noexcept {
    const float t = Clamp01((x - e0) / (e1 - e0));
    return t * t * (3.0f - 2.0f * t);
}

inline float Fract(float x) noexcept {
    return x - std::floor(x);
}

inline Vec4 TransformPoint(const Mat4& m, const Vec3& p) noexcept {
    return {
        m.At(0, 0) * p.x + m.At(1, 0) * p.y + m.At(2, 0) * p.z + m.At(3, 0),
        m.At(0, 1) * p.x + m.At(1, 1) * p.y + m.At(2, 1) * p.z + m.At(3, 1),
        m.At(0, 2) * p.x + m.At(1, 2) * p.y + m.At(2, 2) * p.z + m.At(3, 2),
        m.At(0, 3) * p.x + m.At(1, 3) * p.y + m.At(2, 3) * p.z + m.At(3, 3),
    };
}

enum class MaterialId : uint8_t {
    ChozoArtifact = 0,   // Central rotating bronze-gold cube with cyan energy core
    ChozoRelicAmber = 1, // Left foreground cube with warm amber Chozo glyphs
    ChozoRelicCyan = 2,  // Right foreground cube with cool cyan Chozo glyphs
    ChozoPillar = 3,     // Fluted basalt pillar with glowing vertical conduit
    ChozoFloor = 4,      // Tiled temple stone floor with circuit inlays
    ChozoWall = 5,       // Chiseled sanctuary walls & ceiling
    ChozoMural = 6,      // Back sanctuary wall with glowing Chozo crest
    ChozoPedestal = 7,   // Dark metallic bronze altar pedestal
};

struct Vertex {
    Vec3 pos{};
    Vec2 uv{};
};

struct Triangle {
    std::array<Vertex, 3> v{};
    Vec3 normal{};
    Vec3 tangent{};
    Vec3 bitangent{};
    MaterialId material = MaterialId::ChozoWall;
};

struct PointLight {
    Vec3 pos{};
    Vec3 color{};
    float intensity = 1.0f;
};

struct PbrSample {
    Vec3 albedo{};
    Vec3 emissive{};
    Vec3 ts_normal{0.0f, 0.0f, 1.0f};
    float metallic = 0.0f;
    float roughness = 0.5f;
};

// Procedural Chozo PBR materials with normal-map bevels, carved stone seams, and emissive runes.
PbrSample EvaluateMaterial(MaterialId mat, float u, float v, float time_sec) noexcept {
    PbrSample s{};
    const float pulse = 0.78f + 0.22f * std::sin(time_sec * 3.2f);
    const float pulse_alt = 0.78f + 0.22f * std::sin(time_sec * 3.2f + 1.8f);

    switch (mat) {
        case MaterialId::ChozoArtifact:
        case MaterialId::ChozoRelicAmber:
        case MaterialId::ChozoRelicCyan: {
            const float fu = Fract(u);
            const float fv = Fract(v);
            const float dx = fu - 0.5f;
            const float dy = fv - 0.5f;
            const float edge = std::max(std::fabs(dx), std::fabs(dy));
            const float rad = std::sqrt(dx * dx + dy * dy);

            // Brushed Chozo bronze/gold metallic base
            const float grain = 0.5f + 0.5f * std::sin(fu * 38.0f + std::sin(fv * 16.0f));
            s.albedo = Lerp({0.46f, 0.34f, 0.16f}, {0.68f, 0.52f, 0.24f}, grain * 0.5f);
            s.metallic = 0.86f;
            s.roughness = 0.24f + 0.12f * grain;

            // Beveled border normal perturbation
            float nx = 0.0f;
            float ny = 0.0f;
            if (edge > 0.40f) {
                if (std::fabs(dx) > std::fabs(dy)) {
                    nx = (dx > 0.0f) ? 0.45f : -0.45f;
                } else {
                    ny = (dy > 0.0f) ? 0.45f : -0.45f;
                }
            } else {
                // Concentric carved Chozo glyph ring relief
                const float ring_wave = std::sin(rad * 42.0f);
                const float inv_r = (rad > 1e-4f) ? (1.0f / rad) : 0.0f;
                nx = dx * inv_r * ring_wave * 0.25f;
                ny = dy * inv_r * ring_wave * 0.25f;
            }
            s.ts_normal = Normalize({nx, ny, 1.0f});

            // Glowing energy core & diagonal circuit channels
            const float core = 1.0f - SmoothStep(0.11f, 0.17f, rad);
            const float ring = SmoothStep(0.24f, 0.26f, rad) * (1.0f - SmoothStep(0.29f, 0.31f, rad));
            const float cross_bars =
                (std::fabs(dx) < 0.025f || std::fabs(dy) < 0.025f) && (edge < 0.38f) ? 0.65f : 0.0f;
            const float glow = std::max({core * 1.4f, ring * 1.0f, cross_bars});

            Vec3 glow_col{0.10f, 0.88f, 1.00f}; // Cyan Chozo energy
            float p = pulse;
            if (mat == MaterialId::ChozoRelicAmber) {
                glow_col = {1.00f, 0.56f, 0.12f}; // Warm Samus visor amber
                s.albedo = Lerp({0.30f, 0.24f, 0.20f}, {0.58f, 0.40f, 0.18f}, grain * 0.5f);
                p = pulse_alt;
            } else if (mat == MaterialId::ChozoRelicCyan) {
                glow_col = {0.18f, 0.95f, 0.82f}; // Phazon teal
                s.albedo = Lerp({0.20f, 0.28f, 0.34f}, {0.34f, 0.48f, 0.56f}, grain * 0.5f);
            }
            s.emissive = glow_col * (glow * 1.9f * p);
            break;
        }

        case MaterialId::ChozoPillar: {
            const float fu = Fract(u);
            const float fv = Fract(v * 3.0f);
            const float stone_noise =
                0.5f + 0.5f * std::sin(u * 24.0f + std::cos(v * 31.0f) * 1.5f);

            // Basalt stone with carved horizontal bands
            s.albedo = Lerp({0.14f, 0.15f, 0.17f}, {0.25f, 0.24f, 0.22f}, stone_noise);
            s.metallic = 0.18f;
            s.roughness = 0.62f;

            // Fluted vertical groove + horizontal seam normal map
            const float flute = std::sin(fu * kPi * 6.0f);
            const float seam = (fv < 0.05f || fv > 0.95f) ? ((fv < 0.05f) ? -0.55f : 0.55f) : 0.0f;
            s.ts_normal = Normalize({flute * 0.30f, seam, 1.0f});

            // Bronze trim at top/bottom & central vertical glowing energy conduit
            if (v < 0.12f || v > 0.88f) {
                s.albedo = {0.50f, 0.38f, 0.19f};
                s.metallic = 0.85f;
                s.roughness = 0.30f;
            } else {
                const float strip = 1.0f - SmoothStep(0.05f, 0.09f, std::fabs(fu - 0.5f));
                const float wave = 0.65f + 0.35f * std::sin(v * 14.0f - time_sec * 4.0f);
                s.emissive = Vec3{0.10f, 0.80f, 0.95f} * (strip * 1.35f * wave);
            }
            break;
        }

        case MaterialId::ChozoFloor: {
            const float tu = Fract(u * 6.0f);
            const float tv = Fract(v * 6.0f);
            const int ix = static_cast<int>(std::floor(u * 6.0f));
            const int iy = static_cast<int>(std::floor(v * 6.0f));
            const bool alt = ((ix + iy) & 1) != 0;

            const float tile_edge =
                std::min({tu, 1.0f - tu, tv, 1.0f - tv});
            const bool grout = tile_edge < 0.045f;

            s.albedo = alt ? Vec3{0.13f, 0.14f, 0.16f} : Vec3{0.18f, 0.17f, 0.15f};
            s.metallic = alt ? 0.32f : 0.18f;
            s.roughness = alt ? 0.32f : 0.48f;

            float nx = 0.0f;
            float ny = 0.0f;
            if (grout) {
                s.albedo = {0.06f, 0.065f, 0.075f};
                s.roughness = 0.80f;
                nx = (tu < 0.045f) ? -0.45f : ((tu > 0.955f) ? 0.45f : 0.0f);
                ny = (tv < 0.045f) ? -0.45f : ((tv > 0.955f) ? 0.45f : 0.0f);
            }
            s.ts_normal = Normalize({nx, ny, 1.0f});

            // Subtle glowing sanctuary walkway guide lines
            const float center_line = 1.0f - SmoothStep(0.012f, 0.022f, std::fabs(u - 0.5f));
            const float side_lines =
                1.0f - SmoothStep(0.008f, 0.016f, std::fabs(std::fabs(u - 0.5f) - 0.21f));
            s.emissive = Vec3{0.12f, 0.72f, 0.88f} * (center_line * 0.55f * pulse) +
                         Vec3{0.92f, 0.52f, 0.14f} * (side_lines * 0.40f * pulse_alt);
            break;
        }

        case MaterialId::ChozoWall: {
            const float bu = Fract(u * 5.0f);
            const float bv = Fract(v * 3.0f);
            const float stone = 0.5f + 0.5f * std::sin(u * 19.0f + v * 13.0f);
            s.albedo = Lerp({0.10f, 0.11f, 0.13f}, {0.17f, 0.16f, 0.15f}, stone);
            s.metallic = 0.12f;
            s.roughness = 0.74f;
            float nx = (bu < 0.04f) ? -0.35f : ((bu > 0.96f) ? 0.35f : 0.0f);
            float ny = (bv < 0.04f) ? -0.35f : ((bv > 0.96f) ? 0.35f : 0.0f);
            s.ts_normal = Normalize({nx, ny, 1.0f});

            // Horizontal bronze accent strip along mid-wall
            const float band = 1.0f - SmoothStep(0.02f, 0.04f, std::fabs(v - 0.52f));
            if (band > 0.1f) {
                s.albedo = Lerp(s.albedo, {0.48f, 0.35f, 0.16f}, band);
                s.metallic = 0.75f;
                s.emissive = Vec3{0.85f, 0.48f, 0.12f} * (band * 0.45f * pulse_alt);
            }
            break;
        }

        case MaterialId::ChozoMural: {
            const float dx = u - 0.5f;
            const float dy = v - 0.52f;
            const float r = std::sqrt(dx * dx + dy * dy);
            const float angle = std::atan2(dy, dx);

            s.albedo = {0.11f, 0.12f, 0.15f};
            s.metallic = 0.30f;
            s.roughness = 0.55f;

            // Radial Chozo sunburst & temple ring relief
            const float outer_ring =
                SmoothStep(0.26f, 0.28f, r) * (1.0f - SmoothStep(0.30f, 0.32f, r));
            const float inner_ring =
                SmoothStep(0.12f, 0.135f, r) * (1.0f - SmoothStep(0.155f, 0.17f, r));
            const float rays =
                SmoothStep(0.17f, 0.20f, r) * (1.0f - SmoothStep(0.32f, 0.35f, r)) *
                SmoothStep(0.65f, 0.90f, std::cos(angle * 12.0f));

            const float relief = std::sin(r * 55.0f) * 0.22f;
            const float inv_r = (r > 1e-4f) ? (1.0f / r) : 0.0f;
            s.ts_normal = Normalize({dx * inv_r * relief, dy * inv_r * relief, 1.0f});

            s.emissive = Vec3{0.98f, 0.62f, 0.16f} * ((outer_ring + rays * 0.7f) * 1.45f * pulse_alt) +
                         Vec3{0.12f, 0.86f, 1.00f} * (inner_ring * 1.65f * pulse);
            break;
        }

        case MaterialId::ChozoPedestal: {
            const float fu = Fract(u * 2.0f);
            const float fv = Fract(v * 2.0f);
            s.albedo = {0.26f, 0.21f, 0.15f};
            s.metallic = 0.78f;
            s.roughness = 0.34f;
            const float groove = (std::fabs(fv - 0.5f) < 0.06f) ? 0.45f : 0.0f;
            s.ts_normal = Normalize({0.0f, groove, 1.0f});
            const float glow = (std::fabs(fv - 0.5f) < 0.03f && std::fabs(fu - 0.5f) < 0.35f)
                                   ? 0.9f * pulse
                                   : 0.0f;
            s.emissive = Vec3{0.12f, 0.85f, 0.98f} * glow;
            break;
        }
    }
    return s;
}

// Cook-Torrance GGX PBR shading + emissive + atmospheric depth fog + ACES Filmic tonemap.
Vec3 ShadePixel(const Vec3& world_pos,
                const Vec3& eye_pos,
                const Vec3& face_n,
                const Vec3& face_t,
                const Vec3& face_b,
                MaterialId mat,
                float u,
                float v,
                float time_sec,
                const std::array<PointLight, 3>& lights) noexcept {
    const PbrSample s = EvaluateMaterial(mat, u, v, time_sec);

    // Transform tangent-space normal into Prime world space.
    const Vec3 N = Normalize(face_t * s.ts_normal.x + face_b * s.ts_normal.y + face_n * s.ts_normal.z);
    const Vec3 to_eye = eye_pos - world_pos;
    const float view_dist = to_eye.Length();
    const Vec3 V = (view_dist > 1e-5f) ? (to_eye * (1.0f / view_dist)) : Vec3{0.0f, -1.0f, 0.0f};
    const float NdotV = std::max(Dot(N, V), 0.001f);

    const Vec3 F0 = Lerp({0.04f, 0.04f, 0.04f}, s.albedo, s.metallic);
    const float rough = std::clamp(s.roughness, 0.08f, 1.0f);
    const float a = rough * rough;
    const float a2 = a * a;
    const float k = ((rough + 1.0f) * (rough + 1.0f)) * 0.125f;

    Vec3 lo{};
    for (const auto& light : lights) {
        const Vec3 L_vec = light.pos - world_pos;
        const float dist_sq = std::max(L_vec.LengthSq(), 0.25f);
        const float inv_dist = 1.0f / std::sqrt(dist_sq);
        const Vec3 L = L_vec * inv_dist;
        const float NdotL = std::max(Dot(N, L), 0.0f);
        if (NdotL <= 0.0f) {
            continue;
        }

        const Vec3 H = Normalize(V + L);
        const float NdotH = std::max(Dot(N, H), 0.0f);
        const float HdotV = std::max(Dot(H, V), 0.0f);

        // GGX Normal Distribution
        const float denom_d = (NdotH * NdotH) * (a2 - 1.0f) + 1.0f;
        const float D = a2 / std::max(kPi * denom_d * denom_d, 1e-5f);

        // Smith Schlick-GGX Geometry
        const float gv = NdotV / (NdotV * (1.0f - k) + k);
        const float gl = NdotL / (NdotL * (1.0f - k) + k);
        const float G = gv * gl;

        // Schlick Fresnel
        const float f_pow = std::pow(1.0f - HdotV, 5.0f);
        const Vec3 F{
            F0.x + (1.0f - F0.x) * f_pow,
            F0.y + (1.0f - F0.y) * f_pow,
            F0.z + (1.0f - F0.z) * f_pow,
        };

        const Vec3 spec = F * ((D * G) / std::max(4.0f * NdotV * NdotL, 0.001f));
        const Vec3 kD = Vec3{1.0f - F.x, 1.0f - F.y, 1.0f - F.z} * (1.0f - s.metallic);
        const Vec3 diffuse = Mul(kD, s.albedo) * (1.0f / kPi);

        const float atten = light.intensity / (1.0f + 0.14f * dist_sq);
        const Vec3 radiance = light.color * atten;
        lo = lo + Mul(diffuse + spec, radiance) * NdotL;
    }

    // Hemisphere ambient (cool temple ceiling, warm floor bounce)
    const float hemi = 0.5f + 0.5f * N.z;
    const Vec3 ambient_col = Lerp({0.07f, 0.06f, 0.05f}, {0.06f, 0.11f, 0.15f}, hemi);
    Vec3 color = Mul(s.albedo, ambient_col) * 1.4f + lo + s.emissive;

    // Subtle atmospheric sanctuary fog
    const float fog = 1.0f - std::exp(-view_dist * 0.055f);
    color = Lerp(color, {0.025f, 0.040f, 0.060f}, Clamp01(fog));

    // ACES Filmic tone mapping
    auto aces = [](float x) noexcept -> float {
        const float num = x * (2.51f * x + 0.03f);
        const float den = x * (2.43f * x + 0.59f) + 0.14f;
        return Clamp01(num / den);
    };
    return {aces(color.x), aces(color.y), aces(color.z)};
}

inline uint8_t LinearToSrgb8(float c) noexcept {
    const float clamped = Clamp01(c);
    const float srgb = (clamped <= 0.0031308f)
                           ? (12.92f * clamped)
                           : (1.055f * std::pow(clamped, 1.0f / 2.4f) - 0.055f);
    return static_cast<uint8_t>(std::clamp(std::lround(srgb * 255.0f), 0L, 255L));
}

void PushQuad(std::vector<Triangle>& tris,
              const Vec3& p0,
              const Vec3& p1,
              const Vec3& p2,
              const Vec3& p3,
              const Vec2& uv0,
              const Vec2& uv1,
              const Vec2& uv2,
              const Vec2& uv3,
              MaterialId mat) {
    const Vec3 e1 = p1 - p0;
    const Vec3 e2 = p2 - p0;
    const Vec3 n = Normalize(Cross(e1, e2));
    const Vec3 t = Normalize(e1);
    const Vec3 b = Normalize(Cross(n, t));

    Triangle t0{};
    t0.v = {{{p0, uv0}, {p1, uv1}, {p2, uv2}}};
    t0.normal = n;
    t0.tangent = t;
    t0.bitangent = b;
    t0.material = mat;

    Triangle t1{};
    t1.v = {{{p0, uv0}, {p2, uv2}, {p3, uv3}}};
    t1.normal = n;
    t1.tangent = t;
    t1.bitangent = b;
    t1.material = mat;

    tris.push_back(t0);
    tris.push_back(t1);
}

void AppendBox(std::vector<Triangle>& tris,
               const Vec3& center,
               const Vec3& half_extents,
               const Quat& rot,
               MaterialId mat) {
    auto xf = [&](float lx, float ly, float lz) -> Vec3 {
        return center + rot.Rotate({lx * half_extents.x, ly * half_extents.y, lz * half_extents.z});
    };

    // 6 outward-facing CCW faces in right-handed Prime world space (+X right, +Y fwd, +Z up).
    // Front (-Y, facing camera)
    PushQuad(tris, xf(-1, -1, -1), xf(1, -1, -1), xf(1, -1, 1), xf(-1, -1, 1),
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, mat);
    // Back (+Y)
    PushQuad(tris, xf(1, 1, -1), xf(-1, 1, -1), xf(-1, 1, 1), xf(1, 1, 1),
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, mat);
    // Left (-X)
    PushQuad(tris, xf(-1, 1, -1), xf(-1, -1, -1), xf(-1, -1, 1), xf(-1, 1, 1),
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, mat);
    // Right (+X)
    PushQuad(tris, xf(1, -1, -1), xf(1, 1, -1), xf(1, 1, 1), xf(1, -1, 1),
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, mat);
    // Top (+Z)
    PushQuad(tris, xf(-1, -1, 1), xf(1, -1, 1), xf(1, 1, 1), xf(-1, 1, 1),
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, mat);
    // Bottom (-Z)
    PushQuad(tris, xf(-1, 1, -1), xf(1, 1, -1), xf(1, -1, -1), xf(-1, -1, -1),
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, mat);
}

void BuildChozoTestRoom(std::vector<Triangle>& tris, float time_sec) {
    tris.clear();
    tris.reserve(160);

    // 1. Enclosed Chozo Sanctuary Room (inward-facing quads)
    const float rx = 5.2f;
    const float y_min = -5.0f;
    const float y_max = 6.2f;
    const float z_max = 4.6f;

    // Floor (z = 0, normal +Z)
    PushQuad(tris, {-rx, y_min, 0.0f}, {rx, y_min, 0.0f}, {rx, y_max, 0.0f}, {-rx, y_max, 0.0f},
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, MaterialId::ChozoFloor);
    // Ceiling (z = z_max, normal -Z)
    PushQuad(tris, {-rx, y_max, z_max}, {rx, y_max, z_max}, {rx, y_min, z_max}, {-rx, y_min, z_max},
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, MaterialId::ChozoWall);
    // Back mural wall (y = y_max, normal -Y)
    PushQuad(tris, {-rx, y_max, 0.0f}, {rx, y_max, 0.0f}, {rx, y_max, z_max}, {-rx, y_max, z_max},
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, MaterialId::ChozoMural);
    // Left wall (x = -rx, normal +X)
    PushQuad(tris, {-rx, y_min, 0.0f}, {-rx, y_max, 0.0f}, {-rx, y_max, z_max}, {-rx, y_min, z_max},
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, MaterialId::ChozoWall);
    // Right wall (x = +rx, normal -X)
    PushQuad(tris, {rx, y_max, 0.0f}, {rx, y_min, 0.0f}, {rx, y_min, z_max}, {rx, y_max, z_max},
             {0, 0}, {1, 0}, {1, 1}, {0, 1}, MaterialId::ChozoWall);

    // 2. Four Chozo Temple Pillars flanking the sanctuary
    const Quat pillar_rot = Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, 0.25f * kPi);
    const std::array<Vec3, 4> pillar_centers{{
        {-2.35f, 0.85f, 2.3f},
        {2.35f, 0.85f, 2.3f},
        {-2.85f, 3.45f, 2.3f},
        {2.85f, 3.45f, 2.3f},
    }};
    for (const auto& c : pillar_centers) {
        AppendBox(tris, c, {0.42f, 0.42f, 2.3f}, pillar_rot, MaterialId::ChozoPillar);
    }

    // 3. Stepped Central Altar Pedestal beneath the floating Chozo Artifact
    AppendBox(tris, {0.0f, -0.75f, 0.22f}, {0.85f, 0.85f, 0.22f}, Quat::Identity(),
              MaterialId::ChozoPedestal);
    AppendBox(tris, {0.0f, -0.75f, 0.56f}, {0.55f, 0.55f, 0.14f},
              Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, 0.25f * kPi), MaterialId::ChozoPedestal);

    // 4. Central Rotating Chozo Artifact Cube (mid-foreground, bobbing + spinning)
    const float bob_main = 0.10f * std::sin(time_sec * 2.2f);
    const Quat rot_main =
        (Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, time_sec * 1.15f + 0.55f) *
         Quat::FromAxisAngle({1.0f, 0.0f, 0.0f}, time_sec * 0.72f + 0.42f))
            .Normalized();
    AppendBox(tris, {0.0f, -0.75f, 1.68f + bob_main}, {0.44f, 0.44f, 0.44f}, rot_main,
              MaterialId::ChozoArtifact);

    // 5. Two Near-Foreground Flanking Chozo Holocubes (strong stereo parallax!)
    const float bob_l = 0.08f * std::sin(time_sec * 2.7f + 1.1f);
    const Quat rot_l =
        (Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, -time_sec * 1.45f + 0.4f) *
         Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, time_sec * 0.95f + 0.3f))
            .Normalized();
    AppendBox(tris, {-1.25f, -1.55f, 1.48f + bob_l}, {0.27f, 0.27f, 0.27f}, rot_l,
              MaterialId::ChozoRelicAmber);

    const float bob_r = 0.08f * std::sin(time_sec * 2.7f + 3.4f);
    const Quat rot_r =
        (Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, time_sec * 1.35f - 0.6f) *
         Quat::FromAxisAngle({1.0f, 0.0f, 0.0f}, -time_sec * 0.85f + 0.5f))
            .Normalized();
    AppendBox(tris, {1.25f, -1.55f, 1.84f + bob_r}, {0.27f, 0.27f, 0.27f}, rot_r,
              MaterialId::ChozoRelicCyan);
}

struct ClipVert {
    Vec4 clip{};
    Vec3 world_pos{};
    Vec2 uv{};
};

struct ScreenVert {
    float sx = 0.0f;
    float sy = 0.0f;
    float z_ndc = 0.0f;
    float inv_w = 1.0f;
    Vec3 world_over_w{};
    Vec2 uv_over_w{};
};

// Clips a triangle against the Vulkan reverse-Z near plane: (w_clip - z_clip) >= 0.
int ClipAgainstNearPlane(const std::array<ClipVert, 3>& in_tri,
                         std::array<ClipVert, 4>& out_poly) noexcept {
    auto dist = [](const ClipVert& v) noexcept -> float {
        return v.clip.w - v.clip.z;
    };

    int out_count = 0;
    for (int i = 0; i < 3; ++i) {
        const ClipVert& curr = in_tri[static_cast<size_t>(i)];
        const ClipVert& next = in_tri[static_cast<size_t>((i + 1) % 3)];
        const float d_curr = dist(curr);
        const float d_next = dist(next);
        const bool in_curr = (d_curr >= 0.0f) && (curr.clip.w > 1e-4f);
        const bool in_next = (d_next >= 0.0f) && (next.clip.w > 1e-4f);

        if (in_curr) {
            out_poly[static_cast<size_t>(out_count++)] = curr;
        }
        if (in_curr != in_next) {
            const float denom = d_curr - d_next;
            const float t = (std::fabs(denom) > 1e-7f) ? Clamp01(d_curr / denom) : 0.0f;
            ClipVert inter{};
            inter.clip = {
                curr.clip.x + (next.clip.x - curr.clip.x) * t,
                curr.clip.y + (next.clip.y - curr.clip.y) * t,
                curr.clip.z + (next.clip.z - curr.clip.z) * t,
                curr.clip.w + (next.clip.w - curr.clip.w) * t,
            };
            inter.world_pos = Lerp(curr.world_pos, next.world_pos, t);
            inter.uv = {
                curr.uv.x + (next.uv.x - curr.uv.x) * t,
                curr.uv.y + (next.uv.y - curr.uv.y) * t,
            };
            out_poly[static_cast<size_t>(out_count++)] = inter;
        }
    }
    return out_count;
}

struct ProjectedTri {
    std::array<ScreenVert, 3> v{};
    Vec3 normal{};
    Vec3 tangent{};
    Vec3 bitangent{};
    MaterialId material = MaterialId::ChozoWall;
    int min_x = 0;
    int max_x = -1;
    int min_y = 0;
    int max_y = -1;
    float inv_area = 0.0f;
};

void ProjectSceneForEye(const std::vector<Triangle>& scene,
                        const Mat4& view_proj,
                        const Vec3& eye_pos,
                        uint32_t eye_w,
                        uint32_t eye_h,
                        std::vector<ProjectedTri>& out_tris) {
    out_tris.clear();
    out_tris.reserve(scene.size());

    const float fw = static_cast<float>(eye_w);
    const float fh = static_cast<float>(eye_h);

    for (const auto& tri : scene) {
        // World-space backface culling (unambiguous across Vulkan Y-flip).
        if (Dot(tri.normal, eye_pos - tri.v[0].pos) <= 0.0f) {
            continue;
        }

        std::array<ClipVert, 3> cv{};
        for (size_t i = 0; i < 3; ++i) {
            cv[i].clip = TransformPoint(view_proj, tri.v[i].pos);
            cv[i].world_pos = tri.v[i].pos;
            cv[i].uv = tri.v[i].uv;
        }

        std::array<ClipVert, 4> poly{};
        const int count = ClipAgainstNearPlane(cv, poly);
        if (count < 3) {
            continue;
        }

        auto to_screen = [&](const ClipVert& c) noexcept -> ScreenVert {
            const float inv_w = 1.0f / std::max(c.clip.w, 1e-5f);
            const float ndc_x = c.clip.x * inv_w;
            const float ndc_y = c.clip.y * inv_w;
            const float ndc_z = c.clip.z * inv_w;
            ScreenVert sv{};
            sv.sx = (ndc_x * 0.5f + 0.5f) * fw;
            sv.sy = (ndc_y * 0.5f + 0.5f) * fh;
            sv.z_ndc = ndc_z;
            sv.inv_w = inv_w;
            sv.world_over_w = c.world_pos * inv_w;
            sv.uv_over_w = {c.uv.x * inv_w, c.uv.y * inv_w};
            return sv;
        };

        const ScreenVert s0 = to_screen(poly[0]);
        for (int i = 1; i + 1 < count; ++i) {
            const ScreenVert s1 = to_screen(poly[static_cast<size_t>(i)]);
            const ScreenVert s2 = to_screen(poly[static_cast<size_t>(i + 1)]);

            const float area =
                (s1.sx - s0.sx) * (s2.sy - s0.sy) - (s1.sy - s0.sy) * (s2.sx - s0.sx);
            if (std::fabs(area) < 1e-3f) {
                continue;
            }

            ProjectedTri pt{};
            // Ensure consistent positive signed area for barycentric inside test.
            if (area > 0.0f) {
                pt.v = {s0, s1, s2};
                pt.inv_area = 1.0f / area;
            } else {
                pt.v = {s0, s2, s1};
                pt.inv_area = -1.0f / area;
            }
            pt.normal = tri.normal;
            pt.tangent = tri.tangent;
            pt.bitangent = tri.bitangent;
            pt.material = tri.material;

            const float min_xf = std::min({pt.v[0].sx, pt.v[1].sx, pt.v[2].sx});
            const float max_xf = std::max({pt.v[0].sx, pt.v[1].sx, pt.v[2].sx});
            const float min_yf = std::min({pt.v[0].sy, pt.v[1].sy, pt.v[2].sy});
            const float max_yf = std::max({pt.v[0].sy, pt.v[1].sy, pt.v[2].sy});

            pt.min_x = std::max(0, static_cast<int>(std::floor(min_xf)));
            pt.max_x = std::min(static_cast<int>(eye_w) - 1, static_cast<int>(std::ceil(max_xf)));
            pt.min_y = std::max(0, static_cast<int>(std::floor(min_yf)));
            pt.max_y = std::min(static_cast<int>(eye_h) - 1, static_cast<int>(std::ceil(max_yf)));

            if (pt.min_x <= pt.max_x && pt.min_y <= pt.max_y) {
                out_tris.push_back(pt);
            }
        }
    }
}

void RasterizeBand(const std::vector<ProjectedTri>& tris,
                   const Vec3& eye_pos,
                   const std::array<PointLight, 3>& lights,
                   float time_sec,
                   uint32_t eye_w,
                   uint32_t full_w,
                   uint32_t eye_x_offset,
                   uint32_t y_start,
                   uint32_t y_end,
                   std::vector<uint8_t>& rgb24,
                   std::vector<float>& depth_buf) noexcept {
    // Clear background gradient & reverse-Z depth buffer (far = 0.0f) for this band.
    for (uint32_t y = y_start; y < y_end; ++y) {
        const size_t row_depth_off = static_cast<size_t>(y) * eye_w;
        const size_t row_rgb_off = (static_cast<size_t>(y) * full_w + eye_x_offset) * 3;
        for (uint32_t x = 0; x < eye_w; ++x) {
            depth_buf[row_depth_off + x] = 0.0f;
            rgb24[row_rgb_off + x * 3 + 0] = 6;
            rgb24[row_rgb_off + x * 3 + 1] = 10;
            rgb24[row_rgb_off + x * 3 + 2] = 16;
        }
    }

    const int band_y0 = static_cast<int>(y_start);
    const int band_y1 = static_cast<int>(y_end) - 1;

    for (const auto& tri : tris) {
        if (tri.max_y < band_y0 || tri.min_y > band_y1) {
            continue;
        }
        const int y0 = std::max(tri.min_y, band_y0);
        const int y1 = std::min(tri.max_y, band_y1);
        const int x0 = tri.min_x;
        const int x1 = tri.max_x;

        const ScreenVert& v0 = tri.v[0];
        const ScreenVert& v1 = tri.v[1];
        const ScreenVert& v2 = tri.v[2];

        // Edge function incremental deltas
        const float a12 = v1.sy - v2.sy;
        const float b12 = v2.sx - v1.sx;
        const float a20 = v2.sy - v0.sy;
        const float b20 = v0.sx - v2.sx;
        const float a01 = v0.sy - v1.sy;
        const float b01 = v1.sx - v0.sx;

        const float px0 = static_cast<float>(x0) + 0.5f;
        const float py0 = static_cast<float>(y0) + 0.5f;

        float e0_row = (v2.sx - v1.sx) * (py0 - v1.sy) - (v2.sy - v1.sy) * (px0 - v1.sx);
        float e1_row = (v0.sx - v2.sx) * (py0 - v2.sy) - (v0.sy - v2.sy) * (px0 - v2.sx);
        float e2_row = (v1.sx - v0.sx) * (py0 - v0.sy) - (v1.sy - v0.sy) * (px0 - v0.sx);

        for (int y = y0; y <= y1; ++y) {
            float e0 = e0_row;
            float e1 = e1_row;
            float e2 = e2_row;

            const size_t depth_row = static_cast<size_t>(y) * eye_w;
            const size_t rgb_row = (static_cast<size_t>(y) * full_w + eye_x_offset) * 3;

            for (int x = x0; x <= x1; ++x) {
                if (e0 >= 0.0f && e1 >= 0.0f && e2 >= 0.0f) {
                    const float w0 = e0 * tri.inv_area;
                    const float w1 = e1 * tri.inv_area;
                    const float w2 = e2 * tri.inv_area;

                    // Reverse-Z depth test (near = 1.0, far = 0.0)
                    const float z = w0 * v0.z_ndc + w1 * v1.z_ndc + w2 * v2.z_ndc;
                    const size_t di = depth_row + static_cast<size_t>(x);
                    if (z > depth_buf[di] && z <= 1.0f) {
                        depth_buf[di] = z;

                        const float inv_w = w0 * v0.inv_w + w1 * v1.inv_w + w2 * v2.inv_w;
                        const float w = 1.0f / std::max(inv_w, 1e-6f);

                        const float u =
                            (w0 * v0.uv_over_w.x + w1 * v1.uv_over_w.x + w2 * v2.uv_over_w.x) * w;
                        const float v =
                            (w0 * v0.uv_over_w.y + w1 * v1.uv_over_w.y + w2 * v2.uv_over_w.y) * w;
                        const Vec3 world_pos =
                            (v0.world_over_w * w0 + v1.world_over_w * w1 + v2.world_over_w * w2) * w;

                        const Vec3 rgb = ShadePixel(world_pos, eye_pos, tri.normal, tri.tangent,
                                                    tri.bitangent, tri.material, u, v, time_sec,
                                                    lights);

                        const size_t pi = rgb_row + static_cast<size_t>(x) * 3;
                        rgb24[pi + 0] = LinearToSrgb8(rgb.x);
                        rgb24[pi + 1] = LinearToSrgb8(rgb.y);
                        rgb24[pi + 2] = LinearToSrgb8(rgb.z);
                    }
                }
                e0 += a12;
                e1 += a20;
                e2 += a01;
            }
            e0_row += b12;
            e1_row += b20;
            e2_row += b01;
        }
    }
}

} // namespace

StereoSmokeRenderer::StereoSmokeRenderer(const StereoSmokeConfig& config) noexcept
    : config_(config) {}

StereoSmokeFrame StereoSmokeRenderer::RenderFrame(float time_sec, uint64_t pose_id) const {
    StereoSmokeFrame frame{};
    RenderFrameInto(time_sec, pose_id, frame);
    return frame;
}

void StereoSmokeRenderer::RenderFrameInto(float time_sec,
                                          uint64_t pose_id,
                                          StereoSmokeFrame& out_frame) const {
    const auto t0 = std::chrono::steady_clock::now();

    const uint32_t eye_w = std::max(64u, config_.eye_width);
    const uint32_t eye_h = std::max(64u, config_.eye_height);
    const uint32_t full_w = eye_w * 2;

    out_frame.width = full_w;
    out_frame.height = eye_h;
    out_frame.eye_width = eye_w;
    out_frame.eye_height = eye_h;
    out_frame.rgb24.resize(static_cast<size_t>(full_w) * eye_h * 3);

    // 1. Compute real stereo eye transforms via PrimeVrBridge (with IPD + optional Index canting)
    bridge::PrimeVrBridgeConfig bridge_cfg{};
    bridge_cfg.units_per_meter = 1.5f;
    bridge::PrimeVrBridge vr_bridge(bridge_cfg);

    bridge::VrTrackingFrame tracking{};
    tracking.immersive = true;
    tracking.ipd_meters = config_.ipd_meters;
    tracking.eye_fov = {config_.left_fov, config_.right_fov};
    tracking.base_valid = true;
    tracking.tracking_base_position = {0.0f, 1.6f, 0.0f};
    // Subtle natural head sway in VR space (+X right, +Y up, -Z forward)
    tracking.head.position = {
        0.04f * std::sin(time_sec * 1.1f),
        1.60f + 0.02f * std::cos(time_sec * 1.4f),
        0.0f,
    };
    tracking.head.orientation =
        Quat::FromAxisAngle({0.0f, 1.0f, 0.0f}, 0.05f * std::sin(time_sec * 0.9f));
    tracking.head.pose_id = pose_id;
    tracking.head.valid = true;
    vr_bridge.UpdateTracking(tracking);

    bridge::PrimeTransform body_camera_xf{};
    body_camera_xf.position = {0.0f, -3.55f, 1.68f};
    body_camera_xf.orientation = Quat::Identity();

    bridge::StereoEyeOutput eye_out =
        vr_bridge.ComputeStereoEyeTransforms(body_camera_xf, config_.near_z, config_.far_z);

    // Optional Valve Index outward horizontal canting (+/- cant_angle_deg around local +Z up)
    if (std::fabs(config_.cant_angle_deg) > 1e-4f) {
        const float cant_rad = config_.cant_angle_deg * kDegToRad;
        for (size_t i = 0; i < 2; ++i) {
            // Left eye cants outward left (+cant_rad about +Z); Right eye cants outward right (-cant_rad)
            const float sign = (i == 0) ? 1.0f : -1.0f;
            const Quat cant_q = Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, sign * cant_rad);
            eye_out.eyes[i].world_transform.orientation =
                (eye_out.eyes[i].world_transform.orientation * cant_q).Normalized();
            eye_out.eyes[i].view_matrix = eye_out.eyes[i].world_transform.ToVulkanViewMat4();
        }
    }

    // Populate exact std140 StereoCameraUBO matching our Vulkan multiview PBR pipeline
    StereoCameraUBO ubo{};
    for (size_t i = 0; i < 2; ++i) {
        ubo.view[i] = eye_out.eyes[i].view_matrix;
        ubo.proj[i] = eye_out.eyes[i].projection_matrix;
        ubo.view_proj[i] = MultiplyMat4(ubo.proj[i], ubo.view[i]);
        const Vec3& p = eye_out.eyes[i].world_transform.position;
        ubo.eye_world_pos[i] = {p.x, p.y, p.z, 1.0f};
    }
    ubo.frame_params = {
        time_sec,
        config_.near_z,
        config_.far_z,
        static_cast<float>(pose_id & 0xFFFFFFULL),
    };
    out_frame.camera_ubo = ubo;
    out_frame.eye_output = eye_out;

    // 2. Build animated Chozo PBR sanctuary geometry & dynamic lights
    std::vector<Triangle> scene;
    BuildChozoTestRoom(scene, time_sec);

    const std::array<PointLight, 3> lights{{
        {{-2.1f + 0.45f * std::sin(time_sec * 1.3f), -1.7f, 3.35f},
         {1.00f, 0.68f, 0.32f},
         9.5f},
        {{2.2f + 0.40f * std::cos(time_sec * 1.1f), -0.4f, 2.95f},
         {0.20f, 0.84f, 1.00f},
         8.5f},
        {{0.0f, -0.75f, 1.68f + 0.10f * std::sin(time_sec * 2.2f)},
         {0.25f, 0.90f, 0.96f},
         4.2f},
    }};

    // 3. Project scene for Left (0) and Right (1) eyes using reverse-Z view_proj
    std::array<std::vector<ProjectedTri>, 2> projected_eyes;
    for (size_t eye = 0; eye < 2; ++eye) {
        ProjectSceneForEye(scene, ubo.view_proj[eye], eye_out.eyes[eye].world_transform.position,
                           eye_w, eye_h, projected_eyes[eye]);
    }

    // 4. Parallel scanline-band rasterization into Left [0, eye_w) and Right [eye_w, 2*eye_w)
    uint32_t num_threads = config_.worker_threads;
    if (num_threads == 0) {
        num_threads = std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
    }
    num_threads = std::max(1u, std::min(num_threads, eye_h));

    std::vector<float> depth_left(static_cast<size_t>(eye_w) * eye_h, 0.0f);
    std::vector<float> depth_right(static_cast<size_t>(eye_w) * eye_h, 0.0f);

    auto worker_fn = [&](uint32_t tid) {
        const uint32_t y_start = (eye_h * tid) / num_threads;
        const uint32_t y_end = (eye_h * (tid + 1)) / num_threads;
        if (y_start >= y_end) {
            return;
        }
        RasterizeBand(projected_eyes[0], eye_out.eyes[0].world_transform.position, lights, time_sec,
                      eye_w, full_w, 0, y_start, y_end, out_frame.rgb24, depth_left);
        RasterizeBand(projected_eyes[1], eye_out.eyes[1].world_transform.position, lights, time_sec,
                      eye_w, full_w, eye_w, y_start, y_end, out_frame.rgb24, depth_right);
    };

    if (num_threads == 1) {
        worker_fn(0);
    } else {
        std::vector<std::thread> threads;
        threads.reserve(num_threads - 1);
        for (uint32_t t = 1; t < num_threads; ++t) {
            threads.emplace_back(worker_fn, t);
        }
        worker_fn(0);
        for (auto& th : threads) {
            th.join();
        }
    }

    // 5. Quantitatively verify stereo parallax (mean absolute RGB delta between Left & Right eyes)
    uint64_t diff_sum = 0;
    const uint32_t sample_step = 4;
    uint64_t sample_count = 0;
    for (uint32_t y = 0; y < eye_h; y += sample_step) {
        const size_t row_off = static_cast<size_t>(y) * full_w * 3;
        for (uint32_t x = 0; x < eye_w; x += sample_step) {
            const size_t li = row_off + static_cast<size_t>(x) * 3;
            const size_t ri = row_off + static_cast<size_t>(x + eye_w) * 3;
            diff_sum += static_cast<uint64_t>(std::abs(int(out_frame.rgb24[li + 0]) - int(out_frame.rgb24[ri + 0])));
            diff_sum += static_cast<uint64_t>(std::abs(int(out_frame.rgb24[li + 1]) - int(out_frame.rgb24[ri + 1])));
            diff_sum += static_cast<uint64_t>(std::abs(int(out_frame.rgb24[li + 2]) - int(out_frame.rgb24[ri + 2])));
            sample_count += 3;
        }
    }
    out_frame.mean_eye_disparity =
        (sample_count > 0) ? (static_cast<double>(diff_sum) / static_cast<double>(sample_count)) : 0.0;

    const auto t1 = std::chrono::steady_clock::now();
    out_frame.render_time_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count();
}

bool StereoSmokeRenderer::WritePpm(const StereoSmokeFrame& frame, const std::string& path) {
    if (frame.width == 0 || frame.height == 0 ||
        frame.rgb24.size() != static_cast<size_t>(frame.width) * frame.height * 3) {
        return false;
    }
    std::ofstream ofs(path, std::ios::binary);
    if (!ofs.is_open()) {
        return false;
    }
    ofs << "P6\n" << frame.width << " " << frame.height << "\n255\n";
    ofs.write(reinterpret_cast<const char*>(frame.rgb24.data()),
              static_cast<std::streamsize>(frame.rgb24.size()));
    return ofs.good();
}

} // namespace primevr::vk
