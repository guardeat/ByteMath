// vec.hpp: Vec2 / Vec3 / Vec4 arithmetic, products, lengths, directions and component-wise helpers.

#include "support/print.hpp"
#include "support/random.hpp"

#include <bytee/math/vec.hpp>

#include <doctest/doctest.h>

#include <type_traits>

namespace math = bytee::math;
using math::Vec2;
using math::Vec3;
using math::Vec4;

static_assert(Vec3{} == Vec3{0.0f, 0.0f, 0.0f});
static_assert(Vec3{1, 2, 3} + Vec3{4, 5, 6} == Vec3{5, 7, 9});
static_assert(Vec3{1, 2, 3} - Vec3{4, 5, 6} == Vec3{-3, -3, -3});
static_assert(Vec3{1, 2, 3} * Vec3{4, 5, 6} == Vec3{4, 10, 18});
static_assert(Vec2{4, 9} / Vec2{2, 3} == Vec2{2, 3});
static_assert(Vec4{1, 2, 3, 4} * 2.0f == Vec4{2, 4, 6, 8} && 2.0f * Vec4{1, 2, 3, 4} == Vec4{2, 4, 6, 8});
static_assert(Vec2{2, 4} / 2.0f == Vec2{1, 2});
static_assert(-Vec3{1, -2, 3} == Vec3{-1, 2, -3});
static_assert(math::dot(Vec3{1, 2, 3}, Vec3{4, 5, 6}) == 32.0f);
static_assert(math::dot(Vec4{1, 2, 3, 4}, Vec4{1, 1, 1, 1}) == 10.0f);
static_assert(math::cross(math::axis::x, math::axis::y) == math::axis::z);
static_assert(math::cross(math::axis::y, math::axis::z) == math::axis::x);
static_assert(math::cross(math::axis::z, math::axis::x) == math::axis::y);
static_assert(math::length_squared(Vec3{1, 2, 2}) == 9.0f);
static_assert(math::lerp(Vec2{0, 0}, Vec2{2, 4}, 0.5f) == Vec2{1, 2});
static_assert(math::min(Vec3{1, 5, 3}, Vec3{4, 2, 6}) == Vec3{1, 2, 3});
static_assert(math::max(Vec3{1, 5, 3}, Vec3{4, 2, 6}) == Vec3{4, 5, 6});
static_assert(math::abs(Vec3{-1, 2, -3}) == Vec3{1, 2, 3});
static_assert(math::clamp(Vec3{-1, 0.5f, 3}, Vec3{0, 0, 0}, Vec3{1, 1, 1}) == Vec3{0, 0.5f, 1});
static_assert(math::reflect(Vec3{1, -1, 0}, math::axis::y) == Vec3{1, 1, 0});
static_assert(math::project(Vec3{3, 4, 5}, Vec3{0, 2, 0}) == Vec3{0, 4, 0});
static_assert(math::extend(Vec3{1, 2, 3}, 4.0f) == Vec4{1, 2, 3, 4});
static_assert(Vec4{1, 2, 3, 4}.xyz() == Vec3{1, 2, 3} && Vec3{1, 2, 3}.xy() == Vec2{1, 2});
static_assert(Vec4{1, 2, 3, 4}[3] == 4.0f && Vec3{1, 2, 3}[1] == 2.0f && Vec2{1, 2}[0] == 1.0f);
static_assert(math::approx_equal(Vec3{1, 2, 3}, Vec3{1, 2, 3.000001f}));
static_assert(!math::approx_equal(Vec4{1, 2, 3, 4}, Vec4{1, 2, 3, 4.1f}));

static_assert(math::Vector<Vec2> && math::Vector<Vec3> && math::Vector<Vec4> && !math::Vector<float>);
static_assert(std::is_aggregate_v<Vec3> && std::is_trivially_copyable_v<Vec3>);

TEST_CASE("Compound assignment matches the binary operators") {
    Vec3 v{1, 2, 3};
    v += Vec3{1, 1, 1};
    CHECK(v == Vec3{2, 3, 4});
    v -= Vec3{1, 1, 1};
    CHECK(v == Vec3{1, 2, 3});
    v *= 2.0f;
    CHECK(v == Vec3{2, 4, 6});
    v /= 2.0f;
    CHECK(v == Vec3{1, 2, 3});
    v *= Vec3{2, 3, 4};
    CHECK(v == Vec3{2, 6, 12});
    v /= Vec3{2, 3, 4};
    CHECK(v == Vec3{1, 2, 3});
    v[2] = 7.0f;
    CHECK(v.z == 7.0f);
}

TEST_CASE("Lengths, distances and normalization") {
    CHECK(math::length(Vec3{2, 3, 6}) == doctest::Approx(7.0f));
    CHECK(math::length(Vec2{3, 4}) == doctest::Approx(5.0f));
    CHECK(math::distance(Vec3{1, 1, 1}, Vec3{3, 4, 7}) == doctest::Approx(7.0f));
    CHECK(math::distance_squared(Vec3{1, 1, 1}, Vec3{3, 4, 7}) == doctest::Approx(49.0f));
    CHECK(math::approx_equal(math::normalize(Vec3{0, 3, 4}), Vec3{0, 0.6f, 0.8f}));
    CHECK(math::normalize_or(Vec3{}, math::axis::y) == math::axis::y);
    CHECK(math::normalize_or(Vec3{0.001f, 0, 0}, math::axis::y, 0.01f) == math::axis::y);
    CHECK(math::approx_equal(math::normalize_or(Vec3{2, 0, 0}, math::axis::y), math::axis::x));

    bytee::tests::Random random;
    for (int i = 0; i < 1000; ++i) {
        const Vec4 v = random.vec4();
        CHECK(math::length(math::normalize(v)) == doctest::Approx(1.0f));
    }
}

TEST_CASE("cross is perpendicular to both inputs and follows the right-hand rule") {
    bytee::tests::Random random;
    for (int i = 0; i < 1000; ++i) {
        const Vec3 a = random.vec3();
        const Vec3 b = random.vec3();
        const Vec3 c = math::cross(a, b);
        const float scale = math::length(a) * math::length(b);
        CHECK(math::approx_equal(math::dot(c, a) / scale, 0.0f, 1e-4f));
        CHECK(math::approx_equal(math::dot(c, b) / scale, 0.0f, 1e-4f));
        CHECK(math::approx_equal(math::cross(b, a), -c));
    }
}

TEST_CASE("perpendicular returns a unit vector at a right angle, for every direction") {
    bytee::tests::Random random;
    const Vec3 special[] = {math::axis::x,  math::axis::y,  math::axis::z, -math::axis::x,
                            -math::axis::y, -math::axis::z, Vec3{1, 1, 1}, Vec3{0, 1e-6f, 1}};
    for (const Vec3 v : special) {
        const Vec3 p = math::perpendicular(v);
        CHECK(math::length(p) == doctest::Approx(1.0f));
        CHECK(math::approx_equal(math::dot(p, v), 0.0f));
    }
    for (int i = 0; i < 1000; ++i) {
        const Vec3 v = random.vec3();
        const Vec3 p = math::perpendicular(v);
        CHECK(math::length(p) == doctest::Approx(1.0f));
        CHECK(math::approx_equal(math::dot(p, v) / math::length(v), 0.0f, 1e-4f));
    }
}

TEST_CASE("angle_between measures the unsigned angle, independent of lengths") {
    CHECK(math::angle_between(math::axis::x, math::axis::y) == doctest::Approx(math::k_half_pi));
    CHECK(math::angle_between(math::axis::x, Vec3{5, 0, 0}) == doctest::Approx(0.0f));
    CHECK(math::angle_between(math::axis::x, Vec3{-2, 0, 0}) == doctest::Approx(math::k_pi));
    CHECK(math::angle_between(Vec3{1, 0, 0}, Vec3{3, 3, 0}) == doctest::Approx(math::k_pi / 4.0f));
}
