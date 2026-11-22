// mat.hpp: products, transpose, determinant, inverse, quaternion conversion and look_rotation.

#include "support/print.hpp"
#include "support/random.hpp"

#include <bytee/math/mat.hpp>

#include <doctest/doctest.h>

namespace math = bytee::math;
using math::Mat3;
using math::Mat4;
using math::Quat;
using math::Vec3;
using math::Vec4;

namespace {

constexpr int k_iterations = 2000;

constexpr Mat4 k_sample{{Vec4{2, 0, 1, 0}, Vec4{1, 3, 0, 0}, Vec4{0, 1, 4, 0}, Vec4{5, 6, 7, 1}}};

Mat4 random_mat4(bytee::tests::Random& random) {
    return {{random.vec4(2.0f), random.vec4(2.0f), random.vec4(2.0f), random.vec4(2.0f)}};
}

} // namespace

static_assert(Mat4{} * Vec4{1, 2, 3, 4} == Vec4{1, 2, 3, 4});
static_assert(Mat4{} * k_sample == k_sample && k_sample * Mat4{} == k_sample);
static_assert(math::transpose(math::transpose(k_sample)) == k_sample);
static_assert(math::transpose(k_sample).columns[0] == Vec4{2, 1, 0, 5});
static_assert(math::determinant(Mat4{}) == 1.0f && math::determinant(Mat3{}) == 1.0f);
static_assert(math::determinant(math::scale_matrix(Vec3{2, 3, 4})) == 24.0f);
static_assert(math::transform_point(math::translation_matrix(Vec3{1, 2, 3}), Vec3{1, 1, 1}) == Vec3{2, 3, 4});
static_assert(math::transform_vector(math::translation_matrix(Vec3{1, 2, 3}), Vec3{1, 1, 1}) == Vec3{1, 1, 1});
static_assert(math::transform_point(math::scale_matrix(Vec3{2, 3, 4}), Vec3{1, 1, 1}) == Vec3{2, 3, 4});
static_assert(math::inverse(math::scale_matrix(Vec3{2, 4, 8})) == math::scale_matrix(Vec3{0.5f, 0.25f, 0.125f}));
static_assert(math::inverse(math::translation_matrix(Vec3{1, 2, 3})) == math::translation_matrix(Vec3{-1, -2, -3}));
static_assert(!math::try_inverse(Mat4{{Vec4{}, Vec4{}, Vec4{}, Vec4{}}}).has_value());
static_assert(!math::try_inverse(Mat3{{Vec3{1, 2, 3}, Vec3{2, 4, 6}, Vec3{0, 0, 1}}}).has_value());
static_assert(math::to_mat3(Quat{}) == Mat3{});
static_assert(math::to_mat4(Quat{}) == Mat4{});
static_assert(math::to_mat3(math::to_mat4(Mat3{{Vec3{1, 2, 3}, Vec3{4, 5, 6}, Vec3{7, 8, 9}}})) ==
              Mat3{{Vec3{1, 2, 3}, Vec3{4, 5, 6}, Vec3{7, 8, 9}}});
static_assert(math::to_array(k_sample)[4] == 1.0f && math::to_array(k_sample)[12] == 5.0f);

TEST_CASE("Matrix products compose right to left and match the vector product") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Mat4 a = random_mat4(random);
        const Mat4 b = random_mat4(random);
        const Vec4 v = random.vec4();
        CHECK(math::approx_equal((a * b) * v, a * (b * v), 1e-4f));
        CHECK(math::approx_equal(math::transpose(a * b), math::transpose(b) * math::transpose(a), 1e-5f));
        CHECK(math::determinant(a * b) == doctest::Approx(math::determinant(a) * math::determinant(b)).epsilon(1e-3));
    }
    Mat4 m = k_sample;
    m *= math::translation_matrix(Vec3{1, 0, 0});
    CHECK(m == k_sample * math::translation_matrix(Vec3{1, 0, 0}));
}

TEST_CASE("inverse undoes the matrix") {
    bytee::tests::Random random;
    int tested = 0;
    for (int i = 0; i < k_iterations; ++i) {
        const Mat4 m = random_mat4(random);
        if (math::abs(math::determinant(m)) < 0.1f) {
            continue; // ill-conditioned: the tolerance below would not hold
        }
        ++tested;
        CHECK(math::approx_equal(math::inverse(m) * m, Mat4{}, 1e-3f));
        CHECK(math::approx_equal(m * math::inverse(m), Mat4{}, 1e-3f));
        CHECK(math::approx_equal(*math::try_inverse(m), math::inverse(m)));
        const Mat3 m3 = math::to_mat3(m);
        if (math::abs(math::determinant(m3)) >= 0.1f) {
            CHECK(math::approx_equal(math::inverse(m3) * m3, Mat3{}, 1e-3f));
            CHECK(math::determinant(math::transpose(m3)) == doctest::Approx(math::determinant(m3)));
        }
    }
    CHECK(tested > k_iterations / 2);
    CHECK_FALSE(math::try_inverse(math::scale_matrix(Vec3{1e-3f, 1, 1}), 0.01f).has_value());
}

TEST_CASE("The determinant of a 4x4 matrix matches its cofactor expansion") {
    // Rows (1 2 3 4), (5 6 7 8), (2 6 4 8), (3 1 1 2): determinant 72.
    const Mat4 m = math::transpose(Mat4{{Vec4{1, 2, 3, 4}, Vec4{5, 6, 7, 8}, Vec4{2, 6, 4, 8}, Vec4{3, 1, 1, 2}}});
    CHECK(math::determinant(m) == doctest::Approx(72.0f));
}

TEST_CASE("Rotation matrices and quaternions convert both ways") {
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Quat q = random.rotation();
        const Mat3 m = math::to_mat3(q);
        const Vec3 v = random.vec3();
        CHECK(math::approx_equal(m * v, q * v, 1e-4f));
        CHECK(math::determinant(m) == doctest::Approx(1.0f));
        CHECK(math::approx_equal(math::transpose(m) * m, Mat3{}, 1e-5f));
        CHECK(math::approx_same_rotation(math::to_quat(m), q, 1e-5f));
        CHECK(math::approx_equal(math::transform_vector(math::to_mat4(q), v), q * v, 1e-4f));
    }
    // Each branch of Shepperd's method: half turns about each axis (trace -1) and the identity.
    const Quat half_turns[] = {Quat{1, 0, 0, 0}, Quat{0, 1, 0, 0}, Quat{0, 0, 1, 0}, Quat{}};
    for (const Quat q : half_turns) {
        CHECK(math::approx_same_rotation(math::to_quat(math::to_mat3(q)), q));
    }
}

TEST_CASE("look_rotation points -Z along forward and keeps +Y up") {
    const Quat identity = math::look_rotation(Vec3{0, 0, -1});
    CHECK(math::approx_same_rotation(identity, Quat{}));
    bytee::tests::Random random;
    for (int i = 0; i < k_iterations; ++i) {
        const Vec3 forward = random.vec3();
        const Quat q = math::look_rotation(forward);
        CHECK(math::approx_equal(q * Vec3{0, 0, -1}, math::normalize(forward), 1e-4f));
        const Vec3 up = q * math::axis::y;
        CHECK(math::approx_equal(math::dot(up, forward), 0.0f, 1e-4f));
        CHECK(up.y >= 0.0f);                                           // tilted toward world up, never upside down
        CHECK(math::approx_equal((q * math::axis::x).y, 0.0f, 1e-4f)); // no roll
    }
    // A custom up vector.
    const Quat sideways = math::look_rotation(Vec3{0, 0, -1}, math::axis::x);
    CHECK(math::approx_equal(sideways * math::axis::y, math::axis::x));
}

TEST_CASE("project_point divides by w") {
    Mat4 m;
    m.columns[3].w = 2.0f;
    CHECK(math::project_point(m, Vec3{2, 4, 6}) == Vec3{1, 2, 3});
}
