// projection.hpp: view matrices and reverse-Z projections.

#include "support/print.hpp"
#include "support/random.hpp"

#include <bytee/math/projection.hpp>

#include <doctest/doctest.h>

namespace math = bytee::math;
using math::Mat4;
using math::Vec3;

TEST_CASE("look_to moves the camera to the origin, looking along -Z with +Y up") {
    CHECK(math::approx_equal(math::look_to(Vec3{}, Vec3{0, 0, -1}), Mat4{}));
    bytee::tests::Random random;
    for (int i = 0; i < 1000; ++i) {
        const Vec3 eye = random.vec3();
        const Vec3 forward = random.vec3();
        const Mat4 view = math::look_to(eye, forward);
        CHECK(math::approx_equal(math::transform_point(view, eye), Vec3{}, 1e-4f));
        CHECK(math::approx_equal(math::transform_vector(view, math::normalize(forward)), Vec3{0, 0, -1}, 1e-4f));
        CHECK(math::determinant(view) == doctest::Approx(1.0f)); // rigid: no scale, no mirror
        // The camera's up (view +Y) is tilted toward world up.
        const Vec3 camera_up = math::transform_vector(math::inverse(view), math::axis::y);
        CHECK(camera_up.y >= 0.0f);
    }
}

TEST_CASE("look_at looks at the target, and agrees with look_rotation") {
    const Vec3 eye{1, 2, 3};
    const Vec3 target{-4, 0, 5};
    const Mat4 view = math::look_at(eye, target);
    const Vec3 in_view = math::transform_point(view, target);
    CHECK(math::approx_equal(in_view, Vec3{0, 0, -math::distance(eye, target)}, 1e-4f));
    // The camera's world transform is translation(eye) * rotation(look_rotation): its inverse is the view.
    const Mat4 camera = math::translation_matrix(eye) * math::to_mat4(math::look_rotation(target - eye));
    CHECK(math::approx_equal(math::inverse(camera), view, 1e-4f));
}

TEST_CASE("Infinite reverse-Z perspective: depth 1 at near, approaching 0 at infinity") {
    const float z_near = 0.1f;
    const Mat4 projection = math::perspective_reverse_z(math::radians(60.0f), 16.0f / 9.0f, z_near);
    CHECK(math::project_point(projection, Vec3{0, 0, -z_near}).z == doctest::Approx(1.0f));
    CHECK(math::project_point(projection, Vec3{0, 0, -1e6f}).z == doctest::Approx(0.0f).epsilon(1e-6));
    // Depth decreases with distance.
    CHECK(math::project_point(projection, Vec3{0, 0, -1}).z > math::project_point(projection, Vec3{0, 0, -2}).z);
    // The top edge of the field of view maps to y = 1, the right edge to x = 1.
    const float half_height = std::tan(math::radians(30.0f));
    CHECK(math::project_point(projection, Vec3{0, half_height, -1}).y == doctest::Approx(1.0f));
    CHECK(math::project_point(projection, Vec3{half_height * 16.0f / 9.0f, 0, -1}).x == doctest::Approx(1.0f));
}

TEST_CASE("Finite reverse-Z perspective: depth 1 at near, 0 at far") {
    const Mat4 projection = math::perspective_reverse_z(math::radians(90.0f), 1.0f, 0.5f, 100.0f);
    CHECK(math::project_point(projection, Vec3{0, 0, -0.5f}).z == doctest::Approx(1.0f));
    CHECK(math::project_point(projection, Vec3{0, 0, -100.0f}).z == doctest::Approx(0.0f).scale(1.0));
    CHECK(math::project_point(projection, Vec3{1, 1, -1}).x == doctest::Approx(1.0f));
}

TEST_CASE("Reverse-Z orthographic: the box maps to [-1, 1] x [-1, 1] x [0, 1], near at 1") {
    const Mat4 projection = math::orthographic_reverse_z(-2, 6, -1, 3, 1, 11);
    CHECK(math::approx_equal(math::project_point(projection, Vec3{-2, -1, -1}), Vec3{-1, -1, 1}));
    CHECK(math::approx_equal(math::project_point(projection, Vec3{6, 3, -11}), Vec3{1, 1, 0}));
    CHECK(math::approx_equal(math::project_point(projection, Vec3{2, 1, -6}), Vec3{0, 0, 0.5f}));
}
