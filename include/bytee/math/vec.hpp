#pragma once

// Vec2, Vec3, Vec4: plain float vectors, zero by default. Arithmetic operators work component-wise (also `*` and `/`
// between two vectors); functions shared by all three are written once against the Vector concept.

#include <bytee/math/scalar.hpp>

#include <cmath>
#include <concepts>
#include <cstddef>
#include <type_traits>

namespace bytee::math {

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;

    [[nodiscard]] constexpr float& operator[](std::size_t index) noexcept {
        BYTEE_MATH_ASSERT(index < 2, "Vec2 index out of range");
        return index == 0 ? x : y;
    }
    [[nodiscard]] constexpr float operator[](std::size_t index) const noexcept {
        BYTEE_MATH_ASSERT(index < 2, "Vec2 index out of range");
        return index == 0 ? x : y;
    }

    [[nodiscard]] friend constexpr bool operator==(const Vec2&, const Vec2&) = default;
};

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    [[nodiscard]] constexpr float& operator[](std::size_t index) noexcept {
        BYTEE_MATH_ASSERT(index < 3, "Vec3 index out of range");
        return index == 0 ? x : (index == 1 ? y : z);
    }
    [[nodiscard]] constexpr float operator[](std::size_t index) const noexcept {
        BYTEE_MATH_ASSERT(index < 3, "Vec3 index out of range");
        return index == 0 ? x : (index == 1 ? y : z);
    }

    [[nodiscard]] constexpr Vec2 xy() const noexcept { return {x, y}; }

    [[nodiscard]] friend constexpr bool operator==(const Vec3&, const Vec3&) = default;
};

struct Vec4 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 0.0f;

    [[nodiscard]] constexpr float& operator[](std::size_t index) noexcept {
        BYTEE_MATH_ASSERT(index < 4, "Vec4 index out of range");
        return index == 0 ? x : (index == 1 ? y : (index == 2 ? z : w));
    }
    [[nodiscard]] constexpr float operator[](std::size_t index) const noexcept {
        BYTEE_MATH_ASSERT(index < 4, "Vec4 index out of range");
        return index == 0 ? x : (index == 1 ? y : (index == 2 ? z : w));
    }

    [[nodiscard]] constexpr Vec2 xy() const noexcept { return {x, y}; }
    [[nodiscard]] constexpr Vec3 xyz() const noexcept { return {x, y, z}; }

    [[nodiscard]] friend constexpr bool operator==(const Vec4&, const Vec4&) = default;
};

static_assert(sizeof(Vec2) == 8 && sizeof(Vec3) == 12 && sizeof(Vec4) == 16);
static_assert(std::is_trivially_copyable_v<Vec4> && std::is_standard_layout_v<Vec4>);

template <class Type_>
concept Vector = std::same_as<Type_, Vec2> || std::same_as<Type_, Vec3> || std::same_as<Type_, Vec4>;

// The unit axes of the right-handed, Y-up coordinate system.
namespace axis {
inline constexpr Vec3 x{1.0f, 0.0f, 0.0f};
inline constexpr Vec3 y{0.0f, 1.0f, 0.0f};
inline constexpr Vec3 z{0.0f, 0.0f, 1.0f};
} // namespace axis

[[nodiscard]] constexpr Vec4 extend(Vec3 v, float w) noexcept {
    return {v.x, v.y, v.z, w};
}

namespace detail {

// Applies `function` to each component (or each pair of components) and builds a vector of the results.
template <Vector Vector_, class Function_>
[[nodiscard]] constexpr Vector_ map(Vector_ v, Function_ function) noexcept {
    if constexpr (std::same_as<Vector_, Vec2>) {
        return {function(v.x), function(v.y)};
    } else if constexpr (std::same_as<Vector_, Vec3>) {
        return {function(v.x), function(v.y), function(v.z)};
    } else {
        return {function(v.x), function(v.y), function(v.z), function(v.w)};
    }
}

template <Vector Vector_, class Function_>
[[nodiscard]] constexpr Vector_ map(Vector_ a, Vector_ b, Function_ function) noexcept {
    if constexpr (std::same_as<Vector_, Vec2>) {
        return {function(a.x, b.x), function(a.y, b.y)};
    } else if constexpr (std::same_as<Vector_, Vec3>) {
        return {function(a.x, b.x), function(a.y, b.y), function(a.z, b.z)};
    } else {
        return {function(a.x, b.x), function(a.y, b.y), function(a.z, b.z), function(a.w, b.w)};
    }
}

} // namespace detail

// Arithmetic ---------------------------------------------------------------------------------------------------------

template <Vector Vector_>
[[nodiscard]] constexpr Vector_ operator+(Vector_ a, Vector_ b) noexcept {
    return detail::map(a, b, [](float l, float r) { return l + r; });
}
template <Vector Vector_>
[[nodiscard]] constexpr Vector_ operator-(Vector_ a, Vector_ b) noexcept {
    return detail::map(a, b, [](float l, float r) { return l - r; });
}
template <Vector Vector_>
[[nodiscard]] constexpr Vector_ operator*(Vector_ a, Vector_ b) noexcept {
    return detail::map(a, b, [](float l, float r) { return l * r; });
}
template <Vector Vector_>
[[nodiscard]] constexpr Vector_ operator/(Vector_ a, Vector_ b) noexcept {
    return detail::map(a, b, [](float l, float r) { return l / r; });
}
template <Vector Vector_>
[[nodiscard]] constexpr Vector_ operator-(Vector_ v) noexcept {
    return detail::map(v, [](float c) { return -c; });
}
template <Vector Vector_>
[[nodiscard]] constexpr Vector_ operator*(Vector_ v, float s) noexcept {
    return detail::map(v, [s](float c) { return c * s; });
}
template <Vector Vector_>
[[nodiscard]] constexpr Vector_ operator*(float s, Vector_ v) noexcept {
    return v * s;
}
template <Vector Vector_>
[[nodiscard]] constexpr Vector_ operator/(Vector_ v, float s) noexcept {
    return detail::map(v, [s](float c) { return c / s; });
}

template <Vector Vector_>
constexpr Vector_& operator+=(Vector_& a, Vector_ b) noexcept {
    return a = a + b;
}
template <Vector Vector_>
constexpr Vector_& operator-=(Vector_& a, Vector_ b) noexcept {
    return a = a - b;
}
template <Vector Vector_>
constexpr Vector_& operator*=(Vector_& a, Vector_ b) noexcept {
    return a = a * b;
}
template <Vector Vector_>
constexpr Vector_& operator/=(Vector_& a, Vector_ b) noexcept {
    return a = a / b;
}
template <Vector Vector_>
constexpr Vector_& operator*=(Vector_& v, float s) noexcept {
    return v = v * s;
}
template <Vector Vector_>
constexpr Vector_& operator/=(Vector_& v, float s) noexcept {
    return v = v / s;
}

// Products -----------------------------------------------------------------------------------------------------------

[[nodiscard]] constexpr float dot(Vec2 a, Vec2 b) noexcept {
    return a.x * b.x + a.y * b.y;
}
[[nodiscard]] constexpr float dot(Vec3 a, Vec3 b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
[[nodiscard]] constexpr float dot(Vec4 a, Vec4 b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

// Right-handed: cross(axis::x, axis::y) == axis::z.
[[nodiscard]] constexpr Vec3 cross(Vec3 a, Vec3 b) noexcept {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// Lengths and directions ---------------------------------------------------------------------------------------------

template <Vector Vector_>
[[nodiscard]] constexpr float length_squared(Vector_ v) noexcept {
    return dot(v, v);
}

template <Vector Vector_>
[[nodiscard]] inline float length(Vector_ v) noexcept {
    return std::sqrt(dot(v, v));
}

template <Vector Vector_>
[[nodiscard]] constexpr float distance_squared(Vector_ a, Vector_ b) noexcept {
    return length_squared(b - a);
}

template <Vector Vector_>
[[nodiscard]] inline float distance(Vector_ a, Vector_ b) noexcept {
    return length(b - a);
}

// `v` scaled to unit length. `v` is not zero (asserted); use normalize_or when it may be.
template <Vector Vector_>
[[nodiscard]] inline Vector_ normalize(Vector_ v) noexcept {
    const float size = length(v);
    BYTEE_MATH_ASSERT(size > 0.0f, "normalize: zero-length vector");
    return v * (1.0f / size);
}

// `v` scaled to unit length, or `fallback` when its length is at most `min_length` (default: exactly zero).
template <Vector Vector_>
[[nodiscard]] inline Vector_ normalize_or(Vector_ v, Vector_ fallback, float min_length = 0.0f) noexcept {
    const float size = length(v);
    return size > min_length ? v * (1.0f / size) : fallback;
}

// A unit vector perpendicular to `v` (not zero; asserted). Continuous except where |v.x| and |v.z| swap order.
[[nodiscard]] inline Vec3 perpendicular(Vec3 v) noexcept {
    const Vec3 other = abs(v.x) > abs(v.z) ? Vec3{-v.y, v.x, 0.0f} : Vec3{0.0f, -v.z, v.y};
    return normalize(other);
}

// The angle between `a` and `b` in [0, pi]; both non-zero, any length.
[[nodiscard]] inline float angle_between(Vec3 a, Vec3 b) noexcept {
    return std::atan2(length(cross(a, b)), dot(a, b));
}

// `v` mirrored on the plane with unit `normal`.
template <Vector Vector_>
[[nodiscard]] constexpr Vector_ reflect(Vector_ v, Vector_ normal) noexcept {
    return v - normal * (2.0f * dot(v, normal));
}

// The part of `v` along `onto` (not zero; asserted).
template <Vector Vector_>
[[nodiscard]] constexpr Vector_ project(Vector_ v, Vector_ onto) noexcept {
    const float onto_squared = dot(onto, onto);
    BYTEE_MATH_ASSERT(onto_squared > 0.0f, "project: zero-length vector to project onto");
    return onto * (dot(v, onto) / onto_squared);
}

// Component-wise -----------------------------------------------------------------------------------------------------

template <Vector Vector_>
[[nodiscard]] constexpr Vector_ lerp(Vector_ a, Vector_ b, float t) noexcept {
    return a + (b - a) * t;
}

template <Vector Vector_>
[[nodiscard]] constexpr Vector_ min(Vector_ a, Vector_ b) noexcept {
    return detail::map(a, b, [](float l, float r) { return min(l, r); });
}

template <Vector Vector_>
[[nodiscard]] constexpr Vector_ max(Vector_ a, Vector_ b) noexcept {
    return detail::map(a, b, [](float l, float r) { return max(l, r); });
}

template <Vector Vector_>
[[nodiscard]] constexpr Vector_ abs(Vector_ v) noexcept {
    return detail::map(v, [](float c) { return abs(c); });
}

// Each component clamped to the matching components of `low` and `high` (`low <= high`, asserted).
template <Vector Vector_>
[[nodiscard]] constexpr Vector_ clamp(Vector_ v, Vector_ low, Vector_ high) noexcept {
    BYTEE_MATH_ASSERT(min(low, high) == low, "clamp: low is greater than high");
    return min(max(v, low), high);
}

// Every component approx_equal (see scalar.hpp).
template <Vector Vector_>
[[nodiscard]] constexpr bool approx_equal(Vector_ a, Vector_ b, float tolerance = k_epsilon) noexcept {
    bool equal = approx_equal(a.x, b.x, tolerance) && approx_equal(a.y, b.y, tolerance);
    if constexpr (!std::same_as<Vector_, Vec2>) {
        equal = equal && approx_equal(a.z, b.z, tolerance);
    }
    if constexpr (std::same_as<Vector_, Vec4>) {
        equal = equal && approx_equal(a.w, b.w, tolerance);
    }
    return equal;
}

} // namespace bytee::math
