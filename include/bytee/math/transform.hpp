#pragma once

// Transform: scale, then rotate, then translate (TRS, the glTF order); identity by default.
//
// `parent * child` expresses `child` in `parent`'s space, like matrices. Composition and inversion are exact for
// uniform scale. With non-uniform scale, scales multiply component-wise and the shear a matrix would carry is dropped
// (the usual animation trade-off; use Mat4 when shear matters).

#include <bytee/math/mat.hpp>
#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

#include <type_traits>

namespace bytee::math {

struct Transform {
    Vec3 translation;
    Quat rotation; // unit length
    Vec3 scale{1.0f, 1.0f, 1.0f};

    [[nodiscard]] friend constexpr bool operator==(const Transform&, const Transform&) = default;
};

static_assert(sizeof(Transform) == 40);
static_assert(std::is_trivially_copyable_v<Transform> && std::is_standard_layout_v<Transform>);

// Applying ------------------------------------------------------------------------------------------------------------

[[nodiscard]] constexpr Vec3 transform_point(const Transform& t, Vec3 point) noexcept {
    return t.translation + t.rotation * (t.scale * point);
}

// Directions and offsets: scale and rotation, no translation.
[[nodiscard]] constexpr Vec3 transform_vector(const Transform& t, Vec3 vector) noexcept {
    return t.rotation * (t.scale * vector);
}

// The point that `t` maps to `point`. Every scale component is non-zero (not asserted).
[[nodiscard]] constexpr Vec3 inverse_transform_point(const Transform& t, Vec3 point) noexcept {
    return (conjugate(t.rotation) * (point - t.translation)) / t.scale;
}

// Composition and inversion -------------------------------------------------------------------------------------------

// `child` expressed in `parent`'s space: transform_point(parent * child, p) ==
// transform_point(parent, transform_point(child, p)) for uniform parent scale.
[[nodiscard]] constexpr Transform operator*(const Transform& parent, const Transform& child) noexcept {
    return {transform_point(parent, child.translation), parent.rotation * child.rotation, parent.scale * child.scale};
}

constexpr Transform& operator*=(Transform& parent, const Transform& child) noexcept {
    return parent = parent * child;
}

// The transform undoing `t` (exact for uniform scale). Every scale component is non-zero (not asserted).
[[nodiscard]] constexpr Transform inverse(const Transform& t) noexcept {
    const Quat rotation = conjugate(t.rotation);
    const Vec3 scale = Vec3{1.0f, 1.0f, 1.0f} / t.scale;
    return {scale * (rotation * -t.translation), rotation, scale};
}

// Blending ------------------------------------------------------------------------------------------------------------

// Translation and scale linearly, rotation with nlerp (shortest path): the blend of two poses' joints.
[[nodiscard]] inline Transform lerp(const Transform& a, const Transform& b, float t) noexcept {
    return {lerp(a.translation, b.translation, t), nlerp(a.rotation, b.rotation, t), lerp(a.scale, b.scale, t)};
}

// Conversion ---------------------------------------------------------------------------------------------------------

[[nodiscard]] constexpr Mat4 to_mat4(const Transform& t) noexcept {
    const Mat3 rotation = to_mat3(t.rotation);
    return {{extend(rotation.columns[0] * t.scale.x, 0.0f), extend(rotation.columns[1] * t.scale.y, 0.0f),
             extend(rotation.columns[2] * t.scale.z, 0.0f), extend(t.translation, 1.0f)}};
}

// Decomposes an affine matrix without shear (projective parts are ignored). A negative determinant (mirroring)
// becomes a negative X scale. No column of the 3x3 block is zero (asserted).
[[nodiscard]] inline Transform to_transform(const Mat4& m) noexcept {
    const Mat3 block = to_mat3(m);
    Vec3 scale{length(block.columns[0]), length(block.columns[1]), length(block.columns[2])};
    BYTEE_MATH_ASSERT(scale.x > 0.0f && scale.y > 0.0f && scale.z > 0.0f, "to_transform: zero scale");
    if (determinant(block) < 0.0f) {
        scale.x = -scale.x;
    }
    const Mat3 rotation{{block.columns[0] / scale.x, block.columns[1] / scale.y, block.columns[2] / scale.z}};
    return {m.columns[3].xyz(), to_quat(rotation), scale};
}

// Comparison ---------------------------------------------------------------------------------------------------------

// Translations and scales approx_equal, rotations approx_same_rotation (`q` and `-q` are equal).
[[nodiscard]] constexpr bool approx_equal(const Transform& a, const Transform& b,
                                          float tolerance = k_epsilon) noexcept {
    return approx_equal(a.translation, b.translation, tolerance) &&
           approx_same_rotation(a.rotation, b.rotation, tolerance) && approx_equal(a.scale, b.scale, tolerance);
}

} // namespace bytee::math
