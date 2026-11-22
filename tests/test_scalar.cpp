// scalar.hpp: constants, conversions, clamping, interpolation, tolerant comparison, angle wrapping.

#include <bytee/math/scalar.hpp>

#include <doctest/doctest.h>

namespace math = bytee::math;

static_assert(math::radians(180.0f) == math::k_pi);
static_assert(math::degrees(math::k_half_pi) == 90.0f);
static_assert(math::abs(-2.0f) == 2.0f && math::abs(2.0f) == 2.0f);
static_assert(math::min(1.0f, 2.0f) == 1.0f && math::max(1.0f, 2.0f) == 2.0f);
static_assert(math::clamp(5.0f, 0.0f, 1.0f) == 1.0f && math::clamp(-5.0f, 0.0f, 1.0f) == 0.0f);
static_assert(math::saturate(0.25f) == 0.25f);
static_assert(math::lerp(2.0f, 4.0f, 0.5f) == 3.0f && math::lerp(2.0f, 4.0f, 2.0f) == 6.0f);
static_assert(math::inverse_lerp(2.0f, 4.0f, 3.0f) == 0.5f);
static_assert(math::smoothstep(0.0f, 1.0f, -1.0f) == 0.0f && math::smoothstep(0.0f, 1.0f, 0.5f) == 0.5f &&
              math::smoothstep(0.0f, 1.0f, 2.0f) == 1.0f);

TEST_CASE("approx_equal is absolute near zero and relative for large values") {
    CHECK(math::approx_equal(0.0f, 0.000009f));
    CHECK_FALSE(math::approx_equal(0.0f, 0.00002f));
    CHECK(math::approx_equal(100000.0f, 100000.9f));
    CHECK_FALSE(math::approx_equal(100000.0f, 100003.0f));
    CHECK(math::approx_equal(1.0f, 1.1f, 0.2f));
}

TEST_CASE("wrap_angle maps any angle into [-pi, pi]") {
    CHECK(math::approx_equal(math::wrap_angle(0.5f), 0.5f));
    CHECK(math::approx_equal(math::wrap_angle(0.5f + 3.0f * math::k_two_pi), 0.5f));
    CHECK(math::approx_equal(math::wrap_angle(-0.5f - 2.0f * math::k_two_pi), -0.5f));
    CHECK(math::approx_equal(math::wrap_angle(1.5f * math::k_pi), -0.5f * math::k_pi));
    for (float angle = -50.0f; angle < 50.0f; angle += 0.37f) {
        const float wrapped = math::wrap_angle(angle);
        CHECK(wrapped >= -math::k_pi);
        CHECK(wrapped <= math::k_pi);
        CHECK(math::approx_equal(std::sin(wrapped), std::sin(angle), 1e-4f));
        CHECK(math::approx_equal(std::cos(wrapped), std::cos(angle), 1e-4f));
    }
}
