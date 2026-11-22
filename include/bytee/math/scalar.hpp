#pragma once

// Scalar constants and helpers shared by every other header. All angles are radians.

#include <bytee/math/config.hpp>

#include <cmath>
#include <numbers>

namespace bytee::math {

inline constexpr float k_pi = std::numbers::pi_v<float>;
inline constexpr float k_two_pi = 2.0f * k_pi;
inline constexpr float k_half_pi = 0.5f * k_pi;

// Default tolerance of approx_equal: relative for large magnitudes, absolute below 1.
inline constexpr float k_epsilon = 1e-5f;

[[nodiscard]] constexpr float radians(float degrees) noexcept {
    return degrees * (k_pi / 180.0f);
}

[[nodiscard]] constexpr float degrees(float radians) noexcept {
    return radians * (180.0f / k_pi);
}

[[nodiscard]] constexpr float abs(float value) noexcept {
    return value < 0.0f ? -value : value;
}

[[nodiscard]] constexpr float min(float a, float b) noexcept {
    return b < a ? b : a;
}

[[nodiscard]] constexpr float max(float a, float b) noexcept {
    return a < b ? b : a;
}

// `low <= high` (asserted).
[[nodiscard]] constexpr float clamp(float value, float low, float high) noexcept {
    BYTEE_MATH_ASSERT(low <= high, "clamp: low is greater than high");
    return value < low ? low : (high < value ? high : value);
}

// Clamps to [0, 1].
[[nodiscard]] constexpr float saturate(float value) noexcept {
    return clamp(value, 0.0f, 1.0f);
}

// `a` at t = 0, `b` at t = 1; t outside [0, 1] extrapolates.
[[nodiscard]] constexpr float lerp(float a, float b, float t) noexcept {
    return a + (b - a) * t;
}

// The t for which lerp(a, b, t) == value; `a != b` (asserted).
[[nodiscard]] constexpr float inverse_lerp(float a, float b, float value) noexcept {
    BYTEE_MATH_ASSERT(a != b, "inverse_lerp: a equals b");
    return (value - a) / (b - a);
}

// Hermite step: 0 below `edge0`, 1 above `edge1`, smooth in between. `edge0 < edge1` (asserted).
[[nodiscard]] constexpr float smoothstep(float edge0, float edge1, float value) noexcept {
    BYTEE_MATH_ASSERT(edge0 < edge1, "smoothstep: edge0 is not less than edge1");
    const float t = saturate((value - edge0) / (edge1 - edge0));
    return t * t * (3.0f - 2.0f * t);
}

// |a - b| <= tolerance * max(1, |a|, |b|): absolute near zero, relative for large values.
[[nodiscard]] constexpr bool approx_equal(float a, float b, float tolerance = k_epsilon) noexcept {
    return abs(a - b) <= tolerance * max(1.0f, max(abs(a), abs(b)));
}

// The same angle in [-pi, pi].
[[nodiscard]] inline float wrap_angle(float radians) noexcept {
    return std::remainder(radians, k_two_pi);
}

} // namespace bytee::math
