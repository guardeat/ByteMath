#pragma once

// View and projection matrices. Right-handed view space (the camera looks along -Z, +Y up); reverse-Z clip space with
// depth in [0, 1]: depth 1 at the near plane, 0 at the far plane or infinity (clear to 0, test GREATER). Clip space is
// Y-up; Vulkan's flipped Y is the RHI's business.
//
// Planes are named z_near / z_far: <windows.h> defines `near` and `far` as macros.

#include <bytee/math/mat.hpp>
#include <bytee/math/vec.hpp>

#include <cmath>

namespace bytee::math {

// View matrix of a camera at `eye` looking along `forward`, with +Y as close to `up` as possible. `forward` is not
// zero and not parallel to `up` (asserted); neither needs unit length.
[[nodiscard]] inline Mat4 look_to(Vec3 eye, Vec3 forward, Vec3 up = axis::y) noexcept {
    const Vec3 f = normalize(forward);
    const Vec3 side = cross(f, up);
    const float side_length = length(side);
    BYTEE_MATH_ASSERT(side_length > 1e-6f * length(up), "look_to: up is parallel to forward");
    const Vec3 right = side * (1.0f / side_length);
    const Vec3 camera_up = cross(right, f);
    // Rows: right, camera_up, -forward (the inverse of the camera's rotation), then the rotated -eye.
    return {{Vec4{right.x, camera_up.x, -f.x, 0.0f}, Vec4{right.y, camera_up.y, -f.y, 0.0f},
             Vec4{right.z, camera_up.z, -f.z, 0.0f}, Vec4{-dot(right, eye), -dot(camera_up, eye), dot(f, eye), 1.0f}}};
}

// View matrix of a camera at `eye` looking at `target` (not at `eye`; asserted through look_to).
[[nodiscard]] inline Mat4 look_at(Vec3 eye, Vec3 target, Vec3 up = axis::y) noexcept {
    return look_to(eye, target - eye, up);
}

// Perspective projection with reverse-Z and an infinite far plane. `vertical_fov` in (0, pi) radians, `aspect`
// (width / height) and `z_near` positive (asserted).
[[nodiscard]] inline Mat4 perspective_reverse_z(float vertical_fov, float aspect, float z_near) noexcept {
    BYTEE_MATH_ASSERT(vertical_fov > 0.0f && vertical_fov < k_pi, "perspective_reverse_z: fov outside (0, pi)");
    BYTEE_MATH_ASSERT(aspect > 0.0f, "perspective_reverse_z: aspect is not positive");
    BYTEE_MATH_ASSERT(z_near > 0.0f, "perspective_reverse_z: z_near is not positive");
    const float focal = 1.0f / std::tan(0.5f * vertical_fov);
    return {{Vec4{focal / aspect, 0.0f, 0.0f, 0.0f}, Vec4{0.0f, focal, 0.0f, 0.0f}, Vec4{0.0f, 0.0f, 0.0f, -1.0f},
             Vec4{0.0f, 0.0f, z_near, 0.0f}}};
}

// Perspective projection with reverse-Z and a finite far plane (`z_far > z_near`; asserted).
[[nodiscard]] inline Mat4 perspective_reverse_z(float vertical_fov, float aspect, float z_near, float z_far) noexcept {
    BYTEE_MATH_ASSERT(z_far > z_near, "perspective_reverse_z: z_far is not beyond z_near");
    Mat4 m = perspective_reverse_z(vertical_fov, aspect, z_near);
    // depth = (A z + B) / -z with depth(-z_near) = 1 and depth(-z_far) = 0.
    m.columns[2].z = z_near / (z_far - z_near);
    m.columns[3].z = z_near * z_far / (z_far - z_near);
    return m;
}

// Orthographic projection with reverse-Z of the view-space box [left, right] x [bottom, top] x [-z_far, -z_near].
// `left != right`, `bottom != top`, `z_near != z_far` (asserted).
[[nodiscard]] constexpr Mat4 orthographic_reverse_z(float left, float right, float bottom, float top, float z_near,
                                                    float z_far) noexcept {
    BYTEE_MATH_ASSERT(left != right && bottom != top && z_near != z_far, "orthographic_reverse_z: empty volume");
    const float width = right - left;
    const float height = top - bottom;
    const float depth = z_far - z_near;
    return {{Vec4{2.0f / width, 0.0f, 0.0f, 0.0f}, Vec4{0.0f, 2.0f / height, 0.0f, 0.0f},
             Vec4{0.0f, 0.0f, 1.0f / depth, 0.0f},
             Vec4{-(right + left) / width, -(top + bottom) / height, z_far / depth, 1.0f}}};
}

} // namespace bytee::math
