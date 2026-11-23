#pragma once

// Mat3, Mat4: column-major matrices for column vectors (`m * v`), identity by default. `m.columns[c][r]` is the
// element in row r of column c; the memory layout matches GLSL, so a Mat4 uploads with memcpy or to_array().

#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

#include <array>
#include <bit>
#include <cmath>
#include <optional>
#include <type_traits>

namespace bytee::math {

struct Mat3 {
    std::array<Vec3, 3> columns{Vec3{1.0f, 0.0f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f}, Vec3{0.0f, 0.0f, 1.0f}};

    [[nodiscard]] friend constexpr bool operator==(const Mat3&, const Mat3&) = default;
};

struct Mat4 {
    std::array<Vec4, 4> columns{Vec4{1.0f, 0.0f, 0.0f, 0.0f}, Vec4{0.0f, 1.0f, 0.0f, 0.0f},
                                Vec4{0.0f, 0.0f, 1.0f, 0.0f}, Vec4{0.0f, 0.0f, 0.0f, 1.0f}};

    [[nodiscard]] friend constexpr bool operator==(const Mat4&, const Mat4&) = default;
};

static_assert(sizeof(Mat3) == 36 && sizeof(Mat4) == 64);
static_assert(std::is_trivially_copyable_v<Mat4> && std::is_standard_layout_v<Mat4>);

// Products -----------------------------------------------------------------------------------------------------------

[[nodiscard]] constexpr Vec3 operator*(const Mat3& m, Vec3 v) noexcept {
    return m.columns[0] * v.x + m.columns[1] * v.y + m.columns[2] * v.z;
}

[[nodiscard]] constexpr Vec4 operator*(const Mat4& m, Vec4 v) noexcept {
    return m.columns[0] * v.x + m.columns[1] * v.y + m.columns[2] * v.z + m.columns[3] * v.w;
}

// Applies `b` first, then `a`.
[[nodiscard]] constexpr Mat3 operator*(const Mat3& a, const Mat3& b) noexcept {
    return {{a * b.columns[0], a * b.columns[1], a * b.columns[2]}};
}

// Applies `b` first, then `a`.
[[nodiscard]] constexpr Mat4 operator*(const Mat4& a, const Mat4& b) noexcept {
    return {{a * b.columns[0], a * b.columns[1], a * b.columns[2], a * b.columns[3]}};
}

constexpr Mat3& operator*=(Mat3& a, const Mat3& b) noexcept {
    return a = a * b;
}

constexpr Mat4& operator*=(Mat4& a, const Mat4& b) noexcept {
    return a = a * b;
}

// `m * (p, 1)`, without dividing by w (affine matrices).
[[nodiscard]] constexpr Vec3 transform_point(const Mat4& m, Vec3 point) noexcept {
    return (m * extend(point, 1.0f)).xyz();
}

// `m * (v, 0)`: directions and offsets ignore the translation.
[[nodiscard]] constexpr Vec3 transform_vector(const Mat4& m, Vec3 vector) noexcept {
    return (m * extend(vector, 0.0f)).xyz();
}

// `m * (p, 1)` divided by its w (projections). The resulting w is not zero (asserted).
[[nodiscard]] constexpr Vec3 project_point(const Mat4& m, Vec3 point) noexcept {
    const Vec4 result = m * extend(point, 1.0f);
    BYTEE_MATH_ASSERT(result.w != 0.0f, "project_point: w is zero");
    return result.xyz() * (1.0f / result.w);
}

// Transpose, determinant, inverse ------------------------------------------------------------------------------------

[[nodiscard]] constexpr Mat3 transpose(const Mat3& m) noexcept {
    const auto& [a, b, c] = m.columns;
    return {{Vec3{a.x, b.x, c.x}, Vec3{a.y, b.y, c.y}, Vec3{a.z, b.z, c.z}}};
}

[[nodiscard]] constexpr Mat4 transpose(const Mat4& m) noexcept {
    const auto& [a, b, c, d] = m.columns;
    return {{Vec4{a.x, b.x, c.x, d.x}, Vec4{a.y, b.y, c.y, d.y}, Vec4{a.z, b.z, c.z, d.z}, Vec4{a.w, b.w, c.w, d.w}}};
}

[[nodiscard]] constexpr float determinant(const Mat3& m) noexcept {
    return dot(cross(m.columns[0], m.columns[1]), m.columns[2]);
}

namespace detail {

// Intermediate products shared by the 4x4 determinant and inverse (E. Lengyel, Foundations of Game Engine
// Development, vol. 1, §1.7.5): with columns (a, x), (b, y), (c, z), (d, w) split into xyz and w,
// det = dot(s, v) + dot(t, u).
struct Mat4Parts {
    Vec3 a, b, c, d;
    float x, y, z, w;
    Vec3 s, t, u, v;
};

[[nodiscard]] constexpr Mat4Parts mat4_parts(const Mat4& m) noexcept {
    Mat4Parts p{};
    p.a = m.columns[0].xyz();
    p.b = m.columns[1].xyz();
    p.c = m.columns[2].xyz();
    p.d = m.columns[3].xyz();
    p.x = m.columns[0].w;
    p.y = m.columns[1].w;
    p.z = m.columns[2].w;
    p.w = m.columns[3].w;
    p.s = cross(p.a, p.b);
    p.t = cross(p.c, p.d);
    p.u = p.a * p.y - p.b * p.x;
    p.v = p.c * p.w - p.d * p.z;
    return p;
}

[[nodiscard]] constexpr float determinant(const Mat4Parts& p) noexcept {
    return dot(p.s, p.v) + dot(p.t, p.u);
}

[[nodiscard]] constexpr Mat3 inverse_with_determinant(const Mat3& m, float det) noexcept {
    const auto& [a, b, c] = m.columns;
    const float scale = 1.0f / det;
    // Rows of the inverse: the cross products of the other two columns.
    return transpose(Mat3{{cross(b, c) * scale, cross(c, a) * scale, cross(a, b) * scale}});
}

[[nodiscard]] constexpr Mat4 inverse_with_parts(Mat4Parts p, float det) noexcept {
    const float scale = 1.0f / det;
    p.s *= scale;
    p.t *= scale;
    p.u *= scale;
    p.v *= scale;
    const Vec3 r0 = cross(p.b, p.v) + p.t * p.y;
    const Vec3 r1 = cross(p.v, p.a) - p.t * p.x;
    const Vec3 r2 = cross(p.d, p.u) + p.s * p.w;
    const Vec3 r3 = cross(p.u, p.c) - p.s * p.z;
    // r0..r3 (with the fourth components) are the rows of the inverse.
    return transpose(Mat4{{extend(r0, -dot(p.b, p.t)), extend(r1, dot(p.a, p.t)), extend(r2, -dot(p.d, p.s)),
                           extend(r3, dot(p.c, p.s))}});
}

} // namespace detail

[[nodiscard]] constexpr float determinant(const Mat4& m) noexcept {
    return detail::determinant(detail::mat4_parts(m));
}

// The inverse of `m`; its determinant is not zero (asserted). Use try_inverse when it may be.
[[nodiscard]] constexpr Mat3 inverse(const Mat3& m) noexcept {
    const float det = determinant(m);
    BYTEE_MATH_ASSERT(det != 0.0f, "inverse: singular matrix");
    return detail::inverse_with_determinant(m, det);
}

// The inverse of `m`; its determinant is not zero (asserted). Use try_inverse when it may be.
[[nodiscard]] constexpr Mat4 inverse(const Mat4& m) noexcept {
    const detail::Mat4Parts p = detail::mat4_parts(m);
    const float det = detail::determinant(p);
    BYTEE_MATH_ASSERT(det != 0.0f, "inverse: singular matrix");
    return detail::inverse_with_parts(p, det);
}

// The inverse of `m`, or nothing when |determinant| <= `min_determinant` (default: exactly zero).
[[nodiscard]] constexpr std::optional<Mat3> try_inverse(const Mat3& m, float min_determinant = 0.0f) noexcept {
    const float det = determinant(m);
    if (abs(det) <= min_determinant) {
        return std::nullopt;
    }
    return detail::inverse_with_determinant(m, det);
}

// The inverse of `m`, or nothing when |determinant| <= `min_determinant` (default: exactly zero).
[[nodiscard]] constexpr std::optional<Mat4> try_inverse(const Mat4& m, float min_determinant = 0.0f) noexcept {
    const detail::Mat4Parts p = detail::mat4_parts(m);
    const float det = detail::determinant(p);
    if (abs(det) <= min_determinant) {
        return std::nullopt;
    }
    return detail::inverse_with_parts(p, det);
}

// Construction and conversion ----------------------------------------------------------------------------------------

[[nodiscard]] constexpr Mat4 translation_matrix(Vec3 translation) noexcept {
    Mat4 m;
    m.columns[3] = extend(translation, 1.0f);
    return m;
}

[[nodiscard]] constexpr Mat4 scale_matrix(Vec3 scale) noexcept {
    Mat4 m;
    m.columns[0].x = scale.x;
    m.columns[1].y = scale.y;
    m.columns[2].z = scale.z;
    return m;
}

// The rotation matrix of unit quaternion `q`.
[[nodiscard]] constexpr Mat3 to_mat3(Quat q) noexcept {
    const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    return {{Vec3{1.0f - 2.0f * (yy + zz), 2.0f * (xy + wz), 2.0f * (xz - wy)},
             Vec3{2.0f * (xy - wz), 1.0f - 2.0f * (xx + zz), 2.0f * (yz + wx)},
             Vec3{2.0f * (xz + wy), 2.0f * (yz - wx), 1.0f - 2.0f * (xx + yy)}}};
}

// `m` in the upper-left 3x3 block of an otherwise identity matrix.
[[nodiscard]] constexpr Mat4 to_mat4(const Mat3& m) noexcept {
    return {{extend(m.columns[0], 0.0f), extend(m.columns[1], 0.0f), extend(m.columns[2], 0.0f),
             Vec4{0.0f, 0.0f, 0.0f, 1.0f}}};
}

[[nodiscard]] constexpr Mat4 to_mat4(Quat q) noexcept {
    return to_mat4(to_mat3(q));
}

// The upper-left 3x3 block.
[[nodiscard]] constexpr Mat3 to_mat3(const Mat4& m) noexcept {
    return {{m.columns[0].xyz(), m.columns[1].xyz(), m.columns[2].xyz()}};
}

// The unit quaternion of rotation matrix `m` (orthonormal, determinant +1; not asserted).
[[nodiscard]] inline Quat to_quat(const Mat3& m) noexcept {
    // Element (row r, column c) is m.columns[c][r]. Shepperd's method: divide by the largest of the four
    // candidates for numerical stability.
    const float m00 = m.columns[0].x, m11 = m.columns[1].y, m22 = m.columns[2].z;
    const float m01 = m.columns[1].x, m02 = m.columns[2].x;
    const float m10 = m.columns[0].y, m12 = m.columns[2].y;
    const float m20 = m.columns[0].z, m21 = m.columns[1].z;
    const float trace = m00 + m11 + m22;
    Quat q;
    if (trace > 0.0f) {
        const float s = 2.0f * std::sqrt(trace + 1.0f);
        q = {(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25f * s};
    } else if (m00 > m11 && m00 > m22) {
        const float s = 2.0f * std::sqrt(1.0f + m00 - m11 - m22);
        q = {0.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s};
    } else if (m11 > m22) {
        const float s = 2.0f * std::sqrt(1.0f + m11 - m00 - m22);
        q = {(m01 + m10) / s, 0.25f * s, (m12 + m21) / s, (m02 - m20) / s};
    } else {
        const float s = 2.0f * std::sqrt(1.0f + m22 - m00 - m11);
        q = {(m02 + m20) / s, (m12 + m21) / s, 0.25f * s, (m10 - m01) / s};
    }
    return normalize(q);
}

namespace detail {

// The rotation matrix shared by look_rotation and look_to: columns right, up, -forward (it maps -Z to `forward` and
// +Y as close to `up` as possible). `forward` is not zero and not parallel to `up` (asserted).
[[nodiscard]] inline Mat3 look_basis(Vec3 forward, Vec3 up) noexcept {
    const Vec3 f = normalize(forward);
    const Vec3 side = cross(f, up);
    const float side_length = length(side);
    BYTEE_MATH_ASSERT(side_length > 1e-6f * length(up), "look_rotation / look_to: up is parallel to forward");
    const Vec3 right = side * (1.0f / side_length);
    return {{right, cross(right, f), -f}};
}

} // namespace detail

// The rotation mapping -Z to `forward` and +Y as close to `up` as possible (the camera / object convention).
// `forward` is not zero and not parallel to `up` (asserted); neither needs unit length.
[[nodiscard]] inline Quat look_rotation(Vec3 forward, Vec3 up = axis::y) noexcept {
    return to_quat(detail::look_basis(forward, up));
}

// The 16 floats in memory order (column-major), e.g. for push constants.
[[nodiscard]] constexpr std::array<float, 16> to_array(const Mat4& m) noexcept {
    return std::bit_cast<std::array<float, 16>>(m);
}

// Comparison ---------------------------------------------------------------------------------------------------------

[[nodiscard]] constexpr bool approx_equal(const Mat3& a, const Mat3& b, float tolerance = k_epsilon) noexcept {
    return approx_equal(a.columns[0], b.columns[0], tolerance) && approx_equal(a.columns[1], b.columns[1], tolerance) &&
           approx_equal(a.columns[2], b.columns[2], tolerance);
}

[[nodiscard]] constexpr bool approx_equal(const Mat4& a, const Mat4& b, float tolerance = k_epsilon) noexcept {
    return approx_equal(a.columns[0], b.columns[0], tolerance) && approx_equal(a.columns[1], b.columns[1], tolerance) &&
           approx_equal(a.columns[2], b.columns[2], tolerance) && approx_equal(a.columns[3], b.columns[3], tolerance);
}

} // namespace bytee::math
