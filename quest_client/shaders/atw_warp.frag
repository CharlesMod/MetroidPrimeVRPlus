#version 300 es
#extension GL_OES_EGL_image_external_essl3 : require
precision highp float;

// Zero-copy SurfaceTexture / MediaCodec external OES texture (side-by-side stereo).
uniform samplerExternalOES uVideoTex;

// 0 = left eye (U in [0.0, 0.5]), 1 = right eye (U in [0.5, 1.0]).
uniform int uEyeIndex;

// Rendered eye FOV tangents: (tanLeft, tanRight, tanUp, tanDown).
uniform vec4 uTanHalfFov;

// Chromatic aberration radial scale factors per channel (R, G, B).
// Set to vec3(1.0, 1.0, 1.0) to disable CA compensation.
uniform vec3 uChromaticScale;

in vec2 vEyeUv;
in vec3 vWarpedRay;

out vec4 oFragColor;

vec2 ProjectRayToEyeUv(vec3 ray, float radialScale) {
    // Reject rays pointing behind the rendered view plane.
    if (ray.z >= -1e-4) {
        return vec2(-1.0);
    }
    vec2 proj = (ray.xy / -ray.z) * radialScale;
    float u = (proj.x + uTanHalfFov.x) / (uTanHalfFov.x + uTanHalfFov.y);
    float v = (proj.y + uTanHalfFov.w) / (uTanHalfFov.z + uTanHalfFov.w);
    return vec2(u, v);
}

vec2 EyeUvToSideBySideUv(vec2 eyeUv) {
    float eyeOffset = (uEyeIndex == 0) ? 0.0 : 0.5;
    // Clamp slightly inside the half-frame to prevent bilinear bleed across the stereo seam.
    float u = eyeOffset + clamp(eyeUv.x, 0.001, 0.999) * 0.5;
    float v = clamp(eyeUv.y, 0.001, 0.999);
    return vec2(u, v);
}

bool IsInsideEye(vec2 uv) {
    return uv.x >= 0.0 && uv.x <= 1.0 && uv.y >= 0.0 && uv.y <= 1.0;
}

void main() {
    vec2 uvR = ProjectRayToEyeUv(vWarpedRay, uChromaticScale.r);
    vec2 uvG = ProjectRayToEyeUv(vWarpedRay, uChromaticScale.g);
    vec2 uvB = ProjectRayToEyeUv(vWarpedRay, uChromaticScale.b);

    // Mask out pixels that fall outside the rendered eye frustum during rapid head turns.
    if (!IsInsideEye(uvG)) {
        oFragColor = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }

    float r = IsInsideEye(uvR) ? texture(uVideoTex, EyeUvToSideBySideUv(uvR)).r : 0.0;
    float g = texture(uVideoTex, EyeUvToSideBySideUv(uvG)).g;
    float b = IsInsideEye(uvB) ? texture(uVideoTex, EyeUvToSideBySideUv(uvB)).b : 0.0;

    oFragColor = vec4(r, g, b, 1.0);
}
