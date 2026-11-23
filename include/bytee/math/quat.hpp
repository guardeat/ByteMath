#pragma once

// Quat: rotation quaternion (Hamilton convention, stored x, y, z, w like glTF), identity by default.
//
// `a * b` rotates by `b`, then by `a`; `q * v` rotates a vector. Functions that rotate or interpolate expect unit
// quaternions (not asserted: slightly-off inputs are normal after accumulation; renormalize with `normalize`).

#include <bytee/math/vec.hpp>

#include <cmath>
#include <type_traits>

namespace bytee::math {

struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;

    // The vector part.
    [[nodiscard]] constexpr Vec3 xyz() const noexcept { return {x, y, z}; }

    [[nodiscard]] friend constexpr bool operator==(const Quat&, const Quat&) = default;
};

static_assert(sizeof(Quat) == 16);
static_assert(std::is_trivially_copyable_v<Quat> && std::is_standard_layout_v<Quat>);

struct AxisAngle {
    Vec3 axis; // unit length
    float angle = 0.0f;
};

struct SwingTwist {
    Quat swing; // rotation perpendicular to the twist axis
    Quat twist; // rotation about the twist axis
};

// Arithmetic ---------------------------------------------------------------------------------------------------------

// Hamilton product: rotates by `b`, then by `a`.
[[nodiscard]] constexpr Quat operator*(Quat a, Quat b) noexcept {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, //
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, //
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, //
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

// Rotates `v` by unit quaternion `q`.
[[nodiscard]] constexpr Vec3 operator*(Quat q, Vec3 v) noexcept {
    const Vec3 u = q.xyz();
    const Vec3 t = cross(u, v) * 2.0f;
    return v + t * q.w + cross(u, t);
}

// Component-wise; `q` and `-q` describe the same rotation.
[[nodiscard]] constexpr Quat operator-(Quat q) noexcept {
    return {-q.x, -q.y, -q.z, -q.w};
}
[[nodiscard]] constexpr Quat operator+(Quat a, Quat b) noexcept {
    return {a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w};
}
[[nodiscard]] constexpr Quat operator-(Quat a, Quat b) noexcept {
    return {a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w};
}
[[nodiscard]] constexpr Quat operator*(Quat q, float s) noexcept {
    return {q.x * s, q.y * s, q.z * s, q.w * s};
}
[[nodiscard]] constexpr Quat operator*(float s, Quat q) noexcept {
    return q * s;
}

constexpr Quat& operator*=(Quat& a, Quat b) noexcept {
    return a = a * b;
}

[[nodiscard]] constexpr float dot(Quat a, Quat b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

[[nodiscard]] constexpr float length_squared(Quat q) noexcept {
    return dot(q, q);
}

[[nodiscard]] inline float length(Quat q) noexcept {
    return std::sqrt(dot(q, q));
}

// `q` scaled to unit length; not zero (asserted).
[[nodiscard]] inline Quat normalize(Quat q) noexcept {
    const float size = length(q);
    BYTEE_MATH_ASSERT(size > 0.0f, "normalize: zero-length quaternion");
    return q * (1.0f / size);
}

// The inverse rotation of a unit quaternion.
[[nodiscard]] constexpr Quat conjugate(Quat q) noexcept {
    return {-q.x, -q.y, -q.z, q.w};
}

// The multiplicative inverse of any non-zero quaternion (asserted); equals `conjugate` for unit ones.
[[nodiscard]] constexpr Quat inverse(Quat q) noexcept {
    const float size_squared = length_squared(q);
    BYTEE_MATH_ASSERT(size_squared > 0.0f, "inverse: zero-length quaternion");
    return conjugate(q) * (1.0f / size_squared);
}

// Construction -------------------------------------------------------------------------------------------------------

// Rotation by `angle` radians about unit `axis` (counter-clockwise looking down the axis toward the origin).
[[nodiscard]] inline Quat from_axis_angle(Vec3 axis, float angle) noexcept {
    const float half = 0.5f * angle;
    const float s = std::sin(half);
    return {axis.x * s, axis.y * s, axis.z * s, std::cos(half)};
}

// Exponential map: rotation about `rotation_vector`'s direction by its length in radians. Inverse of
// `to_rotation_vector`; the natural form of angular velocity * time.
[[nodiscard]] inline Quat from_rotation_vector(Vec3 rotation_vector) noexcept {
    const float angle_squared = length_squared(rotation_vector);
    if (angle_squared < 1e-12f) {
        // sin(x / 2) / x ~ 1/2 near zero.
        return normalize(Quat{0.5f * rotation_vector.x, 0.5f * rotation_vector.y, 0.5f * rotation_vector.z, 1.0f});
    }
    const float angle = std::sqrt(angle_squared);
    return from_axis_angle(rotation_vector * (1.0f / angle), angle);
}

// The shortest rotation taking unit vector `from` to unit vector `to`. Opposite vectors rotate by pi about
// `perpendicular(from)`.
[[nodiscard]] inline Quat from_to(Vec3 from, Vec3 to) noexcept {
    // Half-angle trick: (cross(from, to), 1 + cos) normalized is the rotation by the angle between the vectors. Both
    // parts come from the sum `from + to`, which stays exact for nearly opposite vectors, where `1 + dot(from, to)`
    // and the cross product cancel catastrophically: cross(from, to) == cross(from, sum) and
    // 1 + dot(from, to) == |sum|^2 / 2 for unit vectors.
    const Vec3 sum = from + to;
    const float w = 0.5f * dot(sum, sum);
    if (w < 1e-12f) {
        // Opposite within ~1e-6 radians: any perpendicular axis gives a shortest rotation.
        const Vec3 axis = perpendicular(from);
        return {axis.x, axis.y, axis.z, 0.0f};
    }
    const Vec3 c = cross(from, sum);
    return normalize(Quat{c.x, c.y, c.z, w});
}

// Inspection ---------------------------------------------------------------------------------------------------------

// Axis and angle in [0, 2 pi] of unit `q`. The identity yields axis::x and angle 0.
[[nodiscard]] inline AxisAngle to_axis_angle(Quat q) noexcept {
    const float sine = length(q.xyz());
    if (sine < 1e-7f) {
        return {axis::x, 0.0f};
    }
    return {q.xyz() * (1.0f / sine), 2.0f * std::atan2(sine, q.w)};
}

// Logarithmic map: axis * angle of the shortest equivalent rotation (length in [0, pi]). Inverse of
// `from_rotation_vector`.
[[nodiscard]] inline Vec3 to_rotation_vector(Quat q) noexcept {
    if (q.w < 0.0f) {
        q = -q;
    }
    const Vec3 u = q.xyz();
    const float sine = length(u);
    if (sine < 1e-6f) {
        // angle / sin(angle / 2) ~ 2 near zero.
        return u * 2.0f;
    }
    return u * (2.0f * std::atan2(sine, q.w) / sine);
}

// The angle in [0, pi] of the shortest rotation between unit `a` and `b`.
[[nodiscard]] inline float angle_between(Quat a, Quat b) noexcept {
    if (dot(a, b) < 0.0f) {
        b = -b;
    }
    // With half-angle h between the unit 4D vectors, |a - b| = 2 sin(h / 2) and |a + b| = 2 cos(h / 2); the rotation
    // angle is 2 h. Unlike 2 acos(dot), this stays accurate for small angles (acos loses everything below ~1e-3).
    return 4.0f * std::atan2(length(a - b), length(a + b));
}

// Splits unit `q` into `swing * twist`, where `twist` rotates about unit `twist_axis` and `swing` about an axis
// perpendicular to it (joint limits, twist distribution along bones). When `q` swings by exactly pi, the twist is
// undefined and becomes the identity.
[[nodiscard]] inline SwingTwist swing_twist(Quat q, Vec3 twist_axis) noexcept {
    const Vec3 along = twist_axis * dot(q.xyz(), twist_axis);
    Quat twist{along.x, along.y, along.z, q.w};
    const float size_squared = length_squared(twist);
    twist = size_squared < 1e-12f ? Quat{} : twist * (1.0f / std::sqrt(size_squared));
    return {q * conjugate(twist), twist};
}

// Interpolation ------------------------------------------------------------------------------------------------------

// Normalized linear interpolation along the shortest path: fast, smooth, slightly uneven speed. The default for
// blending.
[[nodiscard]] inline Quat nlerp(Quat a, Quat b, float t) noexcept {
    if (dot(a, b) < 0.0f) {
        b = -b;
    }
    return normalize(a + (b - a) * t);
}

// Spherical interpolation along the shortest path at constant angular speed. Falls back to nlerp for nearly equal
// rotations, where both agree.
[[nodiscard]] inline Quat slerp(Quat a, Quat b, float t) noexcept {
    float cosine = dot(a, b);
    if (cosine < 0.0f) {
        b = -b;
        cosine = -cosine;
    }
    if (cosine > 0.9995f) {
        return normalize(a + (b - a) * t);
    }
    const float angle = std::acos(cosine);
    const float inverse_sine = 1.0f / std::sin(angle);
    return a * (std::sin((1.0f - t) * angle) * inverse_sine) + b * (std::sin(t * angle) * inverse_sine);
}

// Comparison ---------------------------------------------------------------------------------------------------------

// Every component approx_equal. `q` and `-q` differ here; see approx_same_rotation.
[[nodiscard]] constexpr bool approx_equal(Quat a, Quat b, float tolerance = k_epsilon) noexcept {
    return approx_equal(a.x, b.x, tolerance) && approx_equal(a.y, b.y, tolerance) &&
           approx_equal(a.z, b.z, tolerance) && approx_equal(a.w, b.w, tolerance);
}

// True when unit `a` and `b` describe the same rotation (`q` and `-q` included).
[[nodiscard]] constexpr bool approx_same_rotation(Quat a, Quat b, float tolerance = k_epsilon) noexcept {
    return approx_equal(a, b, tolerance) || approx_equal(a, -b, tolerance);
}

} // namespace bytee::math
