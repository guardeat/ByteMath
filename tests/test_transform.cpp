// transform.hpp: applying, composing, inverting, blending and converting TRS transforms.

#include "support/print.hpp"
#include "support/random.hpp"

#include <bytee/math/transform.hpp>

#include <doctest/doctest.h>

namespace math = bytee::math;
using math::Mat4;
using math::Quat;
using math::Transform;
using math::Vec3;

namespace {

constexpr int k_iterations = 2000;

} // namespace

static_assert(Transform{} == Transform{Vec3{}, Quat{}, Vec3{1, 1, 1}});
static_assert(math::transform_point(Transform{}, Vec3{1, 2, 3}) == Vec3{1, 2, 3});
static_assert(math::transform_point(Transform{.translation = {1, 2, 3}, .scale = {2, 2, 2}}, Vec3{1, 1, 1}) ==
              Vec3{3, 4, 5});
static_assert(math::transform_vector(Transform{.translation = {1, 2, 3}, .scale = {2, 2, 2}}, Vec3{1, 1, 1}) ==
              Vec3{2, 2, 2});
static_assert(math::to_mat4(Transform{}) == Mat4{});
static_assert(Transform{} * Transform{.translation = {1, 2, 3}} == Transform{.translation = {1, 2, 3}});

TEST_CASE("Applying a transform scales, then rotates, then translates") {
    const Transform t{.translation = {10, 0, 0},
                      .rotation = math::from_axis_angle(math::axis::z, math::k_half_pi),
                      .scale = {2, 3, 4}};
    // (1, 0, 0) -> scaled (2, 0, 0) -> rotated (0, 2, 0) -> translated (10, 2, 0).
    CHECK(math::approx_equal(math::transform_point(t, math::axis::x), Vec3{10, 2, 0}));
    CHECK(math::approx_equal(math::transform_vector(t, math::axis::x), Vec3{0, 2, 0}));
}

TEST_CASE("Transforms agree with their matrices") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Transform t = random.transform(true);
        const Vec3 p = random.vec3();
        const Mat4 m = math::to_mat4(t);
        CHECK(math::approx_equal(math::transform_point(m, p), math::transform_point(t, p), 1e-4f));
        CHECK(math::approx_equal(math::transform_vector(m, p), math::transform_vector(t, p), 1e-4f));
        CHECK(math::approx_equal(math::inverse_transform_point(t, math::transform_point(t, p)), p, 1e-4f));
    }
}

TEST_CASE("Composition matches matrix products (uniform parent scale)") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Transform parent = random.transform();
        const Transform child = random.transform(true);
        const Vec3 p = random.vec3();
        const Transform combined = parent * child;
        CHECK(math::approx_equal(math::to_mat4(combined), math::to_mat4(parent) * math::to_mat4(child), 1e-4f));
        CHECK(math::approx_equal(math::transform_point(combined, p),
                                 math::transform_point(parent, math::transform_point(child, p)), 1e-4f));
    }
    // Associative (uniform scales).
    const Transform a = random.transform();
    const Transform b = random.transform();
    const Transform c = random.transform();
    CHECK(math::approx_equal((a * b) * c, a * (b * c), 1e-4f));
    Transform d = a;
    d *= b;
    CHECK(d == a * b);
}

TEST_CASE("inverse undoes the transform (uniform scale)") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Transform t = random.transform();
        const Vec3 p = random.vec3();
        CHECK(math::approx_equal(t * math::inverse(t), Transform{}, 1e-4f));
        CHECK(math::approx_equal(math::inverse(t) * t, Transform{}, 1e-4f));
        CHECK(
            math::approx_equal(math::transform_point(math::inverse(t), p), math::inverse_transform_point(t, p), 1e-4f));
        CHECK(math::approx_equal(math::to_mat4(math::inverse(t)), math::inverse(math::to_mat4(t)), 1e-4f));
    }
}

TEST_CASE("lerp blends translation and scale linearly and rotation along the shortest path") {
    const Transform a{
        .translation = {0, 0, 0}, .rotation = math::from_axis_angle(math::axis::y, 0.2f), .scale = {1, 1, 1}};
    const Transform b{
        .translation = {2, 4, 6}, .rotation = -math::from_axis_angle(math::axis::y, 0.6f), .scale = {3, 3, 3}};
    const Transform half = math::lerp(a, b, 0.5f);
    CHECK(math::approx_equal(half.translation, Vec3{1, 2, 3}));
    CHECK(math::approx_equal(half.scale, Vec3{2, 2, 2}));
    CHECK(math::approx_same_rotation(half.rotation, math::from_axis_angle(math::axis::y, 0.4f), 1e-4f));
    CHECK(math::approx_equal(math::lerp(a, b, 0.0f), a));
    CHECK(math::approx_equal(math::lerp(a, b, 1.0f), b));
}

TEST_CASE("to_transform decomposes affine matrices without shear") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Transform t = random.transform(true);
        CHECK(math::approx_equal(math::to_transform(math::to_mat4(t)), t, 1e-4f));
    }
    // A mirror becomes a negative X scale and still reproduces the matrix.
    const Mat4 mirror = math::scale_matrix(Vec3{1, -2, 3});
    const Transform mirrored = math::to_transform(mirror);
    CHECK(mirrored.scale.x < 0.0f);
    CHECK(math::approx_equal(math::to_mat4(mirrored), mirror));
}
