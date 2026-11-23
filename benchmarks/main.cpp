// ByteMath micro-benchmarks: the operations animation and rendering run per joint / per object, per element.
//   bytee_math_benchmarks [--quick]   (--quick: 100k elements instead of 1M, for automated runs)
// Build with the release preset for meaningful numbers. Each benchmark runs 5 times; the best run is printed.

#include <bytee/math/math.hpp>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <limits>
#include <random>
#include <string_view>
#include <vector>

namespace math = bytee::math;

namespace {

// Keeps results observable so the optimizer cannot drop the measured work.
volatile float g_sink = 0.0f;

template <class Function_>
void measure(std::string_view name, std::size_t count, Function_&& function) {
    double best = std::numeric_limits<double>::max();
    for (int run = 0; run < 5; ++run) {
        const auto start = std::chrono::steady_clock::now();
        function();
        const std::chrono::duration<double, std::nano> elapsed = std::chrono::steady_clock::now() - start;
        best = std::min(best, elapsed.count());
    }
    std::printf("%-34.*s %8.2f ns/op\n", static_cast<int>(name.size()), name.data(), best / static_cast<double>(count));
}

class Inputs {
private:
    std::mt19937 engine_{12345u};
    std::uniform_real_distribution<float> uniform_{-1.0f, 1.0f};

public:
    float next() { return uniform_(engine_); }
    math::Vec3 vec3() { return {next(), next(), next()}; }
    math::Quat rotation() { return math::normalize(math::Quat{next(), next(), next(), next() + 2.0f}); }
    math::Transform transform() { return {vec3(), rotation(), math::Vec3{1.0f, 1.0f, 1.0f}}; }
    math::Mat4 mat4() { return math::to_mat4(transform()) * math::scale_matrix(math::Vec3{2.0f, 2.0f, 2.0f}); }
};

} // namespace

int main(int argc, char** argv) {
    const bool quick = argc > 1 && std::string_view{argv[1]} == "--quick";
    const std::size_t count = quick ? 100'000 : 1'000'000;
    std::printf("ByteMath benchmarks, %zu elements\n", count);

    Inputs inputs;
    std::vector<math::Vec3> vectors(count);
    std::vector<math::Quat> rotations(count);
    std::vector<math::Quat> other_rotations(count);
    std::vector<math::Transform> transforms(count);
    std::vector<math::Mat4> matrices(count);
    std::vector<std::size_t> parents(count);
    for (std::size_t i = 0; i < count; ++i) {
        vectors[i] = inputs.vec3();
        rotations[i] = inputs.rotation();
        other_rotations[i] = inputs.rotation();
        transforms[i] = inputs.transform();
        matrices[i] = inputs.mat4();
        // A skeleton-like hierarchy: every element's parent comes before it.
        parents[i] = i == 0 ? 0 : i - 1 - (i % 4 == 0 ? std::min<std::size_t>(i - 1, 3) : 0);
    }
    std::vector<math::Vec3> vector_results(count);
    std::vector<math::Quat> rotation_results(count);
    std::vector<math::Transform> transform_results(count);
    std::vector<math::Mat4> matrix_results(count);

    measure("normalize(Vec3)", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            vector_results[i] = math::normalize(vectors[i]);
        }
    });
    measure("Quat * Quat", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            rotation_results[i] = rotations[i] * other_rotations[i];
        }
    });
    measure("Quat * Vec3", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            vector_results[i] = rotations[i] * vectors[i];
        }
    });
    measure("nlerp", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            rotation_results[i] = math::nlerp(rotations[i], other_rotations[i], 0.3f);
        }
    });
    measure("slerp", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            rotation_results[i] = math::slerp(rotations[i], other_rotations[i], 0.3f);
        }
    });
    measure("log + exp (rotation vectors)", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            rotation_results[i] = math::from_rotation_vector(math::to_rotation_vector(rotations[i]));
        }
    });
    measure("swing_twist", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            rotation_results[i] = math::swing_twist(rotations[i], math::axis::y).twist;
        }
    });
    measure("Mat4 * Mat4", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            matrix_results[i] = matrices[i] * matrices[count - 1 - i];
        }
    });
    measure("inverse(Mat4)", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            matrix_results[i] = math::inverse(matrices[i]);
        }
    });
    measure("to_mat4(Transform)", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            matrix_results[i] = math::to_mat4(transforms[i]);
        }
    });
    measure("Transform lerp (pose blend)", count, [&] {
        for (std::size_t i = 0; i < count; ++i) {
            transform_results[i] = math::lerp(transforms[i], transforms[count - 1 - i], 0.3f);
        }
    });
    measure("Transform hierarchy (local->model)", count, [&] {
        transform_results[0] = transforms[0];
        for (std::size_t i = 1; i < count; ++i) {
            transform_results[i] = transform_results[parents[i]] * transforms[i];
        }
    });

    float sum = 0.0f;
    for (std::size_t i = 0; i < count; i += 997) {
        sum += vector_results[i].x + rotation_results[i].w + transform_results[i].translation.y +
               matrix_results[i].columns[3].x;
    }
    g_sink = sum;
    return 0;
}
