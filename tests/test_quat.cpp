// quat.hpp: products, rotation of vectors, construction, rotation vectors, swing-twist and interpolation.

#include "support/print.hpp"
#include "support/random.hpp"

#include <bytee/math/quat.hpp>

#include <doctest/doctest.h>

namespace math = bytee::math;
using math::Quat;
using math::Vec3;

static_assert(Quat{} == Quat{0.0f, 0.0f, 0.0f, 1.0f});
static_assert(Quat{} * Quat{1, 2, 3, 4} == Quat{1, 2, 3, 4});
static_assert(Quat{} * Vec3{1, 2, 3} == Vec3{1, 2, 3});
static_assert(math::conjugate(Quat{1, 2, 3, 4}) == Quat{-1, -2, -3, 4});
static_assert(math::inverse(Quat{0, 0, 0, 2}) == Quat{0, 0, 0, 0.5f});
static_assert(math::dot(Quat{1, 2, 3, 4}, Quat{1, 1, 1, 1}) == 10.0f);
// i * j == k (Hamilton).
static_assert(Quat{1, 0, 0, 0} * Quat{0, 1, 0, 0} == Quat{0, 0, 1, 0});

namespace {

constexpr int k_iterations = 2000;

} // namespace

TEST_CASE("from_axis_angle rotates counter-clockwise about the axis") {
    const Quat quarter_y = math::from_axis_angle(math::axis::y, math::k_half_pi);
    CHECK(math::approx_equal(quarter_y * math::axis::x, -math::axis::z));
    CHECK(math::approx_equal(quarter_y * math::axis::z, math::axis::x));
    const Quat quarter_z = math::from_axis_angle(math::axis::z, math::k_half_pi);
    CHECK(math::approx_equal(quarter_z * math::axis::x, math::axis::y));
    const Quat quarter_x = math::from_axis_angle(math::axis::x, math::k_half_pi);
    CHECK(math::approx_equal(quarter_x * math::axis::y, math::axis::z));
}

TEST_CASE("Products compose rotations right to left and keep lengths") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Quat a = random.rotation();
        const Quat b = random.rotation();
        const Vec3 v = random.vec3();
        CHECK(math::approx_equal((a * b) * v, a * (b * v), 1e-4f));
        CHECK(math::length(a * v) == doctest::Approx(math::length(v)).epsilon(1e-4));
        CHECK(math::approx_equal(math::conjugate(a) * (a * v), v, 1e-4f));
        CHECK(math::approx_same_rotation(a * math::inverse(a), Quat{}));
        CHECK(math::length(a * b) == doctest::Approx(1.0f));
    }
}

TEST_CASE("Axis-angle round trip") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Vec3 axis = random.unit_vec3();
        const float angle = random.uniform(0.01f, math::k_two_pi - 0.01f);
        const math::AxisAngle result = math::to_axis_angle(math::from_axis_angle(axis, angle));
        CHECK(result.angle == doctest::Approx(angle).epsilon(1e-3));
        CHECK(math::approx_equal(result.axis, axis, 1e-3f));
    }
    const math::AxisAngle identity = math::to_axis_angle(Quat{});
    CHECK(identity.angle == 0.0f);
    CHECK(identity.axis == math::axis::x);
}

TEST_CASE("Rotation vectors (exp / log) round trip along the shortest path") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Quat q = random.rotation();
        const Vec3 v = math::to_rotation_vector(q);
        CHECK(math::length(v) <= math::k_pi + 1e-4f);
        CHECK(math::approx_same_rotation(math::from_rotation_vector(v), q, 1e-4f));
    }
    // Tiny rotations stay accurate (angular velocity * small time step).
    const Vec3 tiny{1e-5f, -2e-5f, 3e-6f};
    CHECK(math::approx_equal(math::to_rotation_vector(math::from_rotation_vector(tiny)), tiny, 1e-9f));
    CHECK(math::from_rotation_vector(Vec3{}) == Quat{});
    CHECK(math::to_rotation_vector(Quat{}) == Vec3{});
    // q and -q give the same (shortest) rotation vector.
    const Quat q = math::from_axis_angle(math::axis::y, 2.5f);
    CHECK(math::approx_equal(math::to_rotation_vector(-q), math::to_rotation_vector(q)));
}

TEST_CASE("from_to rotates one direction onto another, including opposite ones") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Vec3 from = random.unit_vec3();
        const Vec3 to = random.unit_vec3();
        const Quat q = math::from_to(from, to);
        CHECK(math::length(q) == doctest::Approx(1.0f));
        CHECK(math::approx_equal(q * from, to, 1e-4f));
        // Shortest: the angle of the rotation is the angle between the vectors.
        CHECK(math::angle_between(q, Quat{}) == doctest::Approx(math::angle_between(from, to)).epsilon(1e-3));
    }
    const Vec3 directions[] = {math::axis::x, math::axis::y, math::axis::z, Vec3{0.6f, 0.0f, 0.8f}};
    for (const Vec3 from : directions) {
        CHECK(math::approx_equal(math::from_to(from, -from) * from, -from));
        CHECK(math::approx_same_rotation(math::from_to(from, from), Quat{}));
    }
}

TEST_CASE("from_to stays accurate for nearly opposite directions") {
    // 1 + dot(from, to) cancels catastrophically here; the rotation must still land on `to`.
    bytee::tests::Random random;
    const float offsets[] = {1e-2f, 3e-3f, 1e-3f, 1e-4f, 1e-5f, 1e-6f, 1e-7f};
    for (const float offset : offsets) {
        for (int i = 0; i < 200; ++i) {
            const Vec3 from = random.unit_vec3();
            const Vec3 to = math::from_axis_angle(math::perpendicular(from), math::k_pi - offset) * from;
            const Quat q = math::from_to(from, to);
            CHECK(math::length(q) == doctest::Approx(1.0f));
            CHECK(math::approx_equal(q * from, to, 1e-5f));
        }
    }
}

TEST_CASE("angle_between measures the shortest rotation between two orientations") {
    const Quat a = math::from_axis_angle(math::axis::z, 0.3f);
    const Quat b = math::from_axis_angle(math::axis::z, 1.0f);
    CHECK(math::angle_between(a, b) == doctest::Approx(0.7f));
    CHECK(math::angle_between(a, -b) == doctest::Approx(0.7f));
    CHECK(math::angle_between(Quat{}, math::from_axis_angle(math::axis::x, 1.5f * math::k_pi)) ==
          doctest::Approx(0.5f * math::k_pi));
    CHECK(math::angle_between(a, a) == 0.0f);
    // Small angles stay accurate (an acos of the dot product rounds everything below ~1e-3 radians).
    const float small_angles[] = {1e-3f, 1e-4f, 1e-5f};
    for (const float angle : small_angles) {
        const Quat c = math::from_axis_angle(Vec3{0.6f, 0.0f, 0.8f}, angle) * b;
        CHECK(math::angle_between(b, c) == doctest::Approx(angle).epsilon(1e-2));
        CHECK(math::angle_between(b, -c) == doctest::Approx(angle).epsilon(1e-2));
    }
}

TEST_CASE("swing_twist splits a rotation into a perpendicular swing and a twist about the axis") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Quat q = random.rotation();
        const Vec3 axis = random.unit_vec3();
        const math::SwingTwist parts = math::swing_twist(q, axis);
        CHECK(math::approx_same_rotation(parts.swing * parts.twist, q, 1e-4f));
        CHECK(math::length(parts.twist) == doctest::Approx(1.0f));
        CHECK(math::length(parts.swing) == doctest::Approx(1.0f));
        // The twist leaves its axis in place; the swing's axis is perpendicular to it.
        CHECK(math::approx_equal(parts.twist * axis, axis, 1e-4f));
        CHECK(math::approx_equal(math::dot(parts.swing.xyz(), axis), 0.0f, 1e-4f));
    }
    // Pure twist and pure swing.
    const Quat twist = math::from_axis_angle(math::axis::y, 0.8f);
    const math::SwingTwist pure_twist = math::swing_twist(twist, math::axis::y);
    CHECK(math::approx_same_rotation(pure_twist.twist, twist));
    CHECK(math::approx_same_rotation(pure_twist.swing, Quat{}));
    const Quat swing = math::from_axis_angle(math::axis::x, 0.8f);
    const math::SwingTwist pure_swing = math::swing_twist(swing, math::axis::y);
    CHECK(math::approx_same_rotation(pure_swing.swing, swing));
    CHECK(math::approx_same_rotation(pure_swing.twist, Quat{}));
    // A swing of exactly pi leaves the twist undefined: identity.
    const math::SwingTwist half_turn = math::swing_twist(Quat{1, 0, 0, 0}, math::axis::y);
    CHECK(half_turn.twist == Quat{});
    CHECK(math::approx_same_rotation(half_turn.swing, Quat{1, 0, 0, 0}));
}

TEST_CASE("slerp moves at constant angular speed along the shortest path") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Quat a = random.rotation();
        const Quat b = random.rotation();
        const float total = math::angle_between(a, b);
        const float t = random.uniform(0.0f, 1.0f);
        const Quat q = math::slerp(a, b, t);
        CHECK(math::length(q) == doctest::Approx(1.0f));
        CHECK(math::angle_between(a, q) == doctest::Approx(t * total).epsilon(1e-3).scale(1.0));
        CHECK(math::angle_between(q, b) == doctest::Approx((1.0f - t) * total).epsilon(1e-3).scale(1.0));
        CHECK(math::approx_same_rotation(math::slerp(a, b, 0.0f), a, 1e-4f));
        CHECK(math::approx_same_rotation(math::slerp(a, b, 1.0f), b, 1e-4f));
    }
    // Nearly equal rotations take the nlerp path and still interpolate.
    const Quat a = math::from_axis_angle(math::axis::z, 0.0f);
    const Quat b = math::from_axis_angle(math::axis::z, 0.01f);
    CHECK(math::angle_between(a, math::slerp(a, b, 0.5f)) == doctest::Approx(0.005f).epsilon(1e-2));
}

TEST_CASE("nlerp takes the shortest path and stays between its ends") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Quat a = random.rotation();
        const Quat b = random.rotation();
        const float total = math::angle_between(a, b);
        const Quat q = math::nlerp(a, b, random.uniform(0.0f, 1.0f));
        CHECK(math::length(q) == doctest::Approx(1.0f));
        CHECK(math::angle_between(a, q) + math::angle_between(q, b) == doctest::Approx(total).epsilon(1e-3));
    }
    // b on the other hemisphere: still the short way round.
    const Quat a = math::from_axis_angle(math::axis::z, 0.2f);
    const Quat b = -math::from_axis_angle(math::axis::z, 0.6f);
    CHECK(math::approx_same_rotation(math::nlerp(a, b, 0.5f), math::from_axis_angle(math::axis::z, 0.4f), 1e-4f));
}
