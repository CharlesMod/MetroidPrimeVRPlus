#version 300 es
precision highp float;

// Fullscreen quad vertex attributes in NDC [-1, 1] and eye-local UV [0, 1].
layout(location = 0) in vec2 aPosNdc;
layout(location = 1) in vec2 aUv;

// 4x4 homogeneous rotational Async Timewarp matrix:
//   delta_q = latest_head_pose * inverse(rendered_pose)
// In the shader we warp a current eye ray back into the rendered pose frame
// using the inverse (transpose) of the orthogonal rotation matrix, or pass
// uAtwInvRotation directly from AtwReprojector::ComputeReprojection().
uniform mat4 uAtwReprojection;
uniform vec4 uTanHalfFov; // (tanLeft, tanRight, tanUp, tanDown) in radians-tan

out vec2 vEyeUv;
out vec3 vWarpedRay;

void main() {
    gl_Position = vec4(aPosNdc, 0.0, 1.0);
    vEyeUv = aUv;

    // Reconstruct the current eye-space view ray (right-handed VR: +X right, +Y up, -Z forward).
    float rayX = mix(-uTanHalfFov.x, uTanHalfFov.y, aUv.x);
    float rayY = mix(-uTanHalfFov.w, uTanHalfFov.z, aUv.y);
    vec3 currentRay = normalize(vec3(rayX, rayY, -1.0));

    // Apply transpose of the orthogonal ATW rotation matrix to map the current
    // display-time ray back to the orientation used when the PC rendered the frame.
    mat3 invAtwRot = transpose(mat3(uAtwReprojection));
    vWarpedRay = invAtwRot * currentRay;
}
