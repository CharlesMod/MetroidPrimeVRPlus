#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace primevr {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Vec3 operator+(const Vec3& r) const noexcept { return {x + r.x, y + r.y, z + r.z}; }
    constexpr Vec3 operator-(const Vec3& r) const noexcept { return {x - r.x, y - r.y, z - r.z}; }
    constexpr Vec3 operator*(float s) const noexcept { return {x * s, y * s, z * s}; }

    float LengthSq() const noexcept { return x * x + y * y + z * z; }
    float Length() const noexcept { return std::sqrt(LengthSq()); }
};

struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;

    static constexpr Quat Identity() noexcept { return {0.0f, 0.0f, 0.0f, 1.0f}; }

    Quat Normalized() const noexcept {
        const float len = std::sqrt(x * x + y * y + z * z + w * w);
        if (len <= 1e-8f) {
            return Identity();
        }
        const float inv = 1.0f / len;
        return {x * inv, y * inv, z * inv, w * inv};
    }

    Quat operator*(const Quat& r) const noexcept {
        return {
            w * r.x + x * r.w + y * r.z - z * r.y,
            w * r.y - x * r.z + y * r.w + z * r.x,
            w * r.z + x * r.y - y * r.x + z * r.w,
            w * r.w - x * r.x - y * r.y - z * r.z,
        };
    }

    Vec3 Rotate(const Vec3& v) const noexcept {
        const Vec3 u{x, y, z};
        const float dot_uv = u.x * v.x + u.y * v.y + u.z * v.z;
        const float dot_uu = u.x * u.x + u.y * u.y + u.z * u.z;
        const Vec3 cross_uv{
            u.y * v.z - u.z * v.y,
            u.z * v.x - u.x * v.z,
            u.x * v.y - u.y * v.x,
        };
        return u * (2.0f * dot_uv) + v * (w * w - dot_uu) + cross_uv * (2.0f * w);
    }

    static Quat FromAxisAngle(const Vec3& axis, float radians) noexcept {
        const float len = axis.Length();
        if (len <= 1e-8f || std::fabs(radians) <= 1e-8f) {
            return Identity();
        }
        const float half = 0.5f * radians;
        const float s = std::sin(half) / len;
        return {axis.x * s, axis.y * s, axis.z * s, std::cos(half)};
    }

    static Quat Nlerp(const Quat& a, Quat b, float t) noexcept {
        const float dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
        if (dot < 0.0f) {
            b = {-b.x, -b.y, -b.z, -b.w};
        }
        const float k = 1.0f - t;
        return Quat{a.x * k + b.x * t, a.y * k + b.y * t, a.z * k + b.z * t, a.w * k + b.w * t}
            .Normalized();
    }
};

// Column-major 4x4 matrix (Vulkan / GLSL convention).
struct Mat4 {
    std::array<float, 16> m{
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1,
    };

    float& At(int col, int row) noexcept { return m[col * 4 + row]; }
    float At(int col, int row) const noexcept { return m[col * 4 + row]; }
};

// Right-handed VR space (+X right, +Y up, -Z forward) ->
// Metroid Prime world space (+X right, +Y forward, +Z up).
inline constexpr Vec3 VrToPrimeVec(const Vec3& v) noexcept { return {v.x, -v.z, v.y}; }

inline constexpr Quat VrToPrimeQuat(const Quat& q) noexcept { return {q.x, -q.z, q.y, q.w}; }

inline constexpr Vec3 PrimeToVrVec(const Vec3& v) noexcept { return {v.x, v.z, -v.y}; }

} // namespace primevr
