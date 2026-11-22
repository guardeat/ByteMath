#pragma once

// Deterministic random inputs for identity tests (fixed seed: failures reproduce).

#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

#include <cstdint>
#include <random>

namespace bytee::tests {

class Random {
private:
    std::mt19937 engine_;

public:
    explicit Random(std::uint32_t seed = 12345u)
        : engine_(seed) {}

    // Uniform in [low, high).
    float uniform(float low = -1.0f, float high = 1.0f) {
        return std::uniform_real_distribution<float>{low, high}(engine_);
    }

    math::Vec2 vec2(float extent = 10.0f) { return {uniform(-extent, extent), uniform(-extent, extent)}; }
    math::Vec3 vec3(float extent = 10.0f) {
        return {uniform(-extent, extent), uniform(-extent, extent), uniform(-extent, extent)};
    }
    math::Vec4 vec4(float extent = 10.0f) {
        return {uniform(-extent, extent), uniform(-extent, extent), uniform(-extent, extent), uniform(-extent, extent)};
    }

    // Uniformly distributed on the unit sphere.
    math::Vec3 unit_vec3() {
        for (;;) {
            const math::Vec3 v = vec3(1.0f);
            const float size_squared = math::length_squared(v);
            if (size_squared > 1e-4f && size_squared <= 1.0f) {
                return v / std::sqrt(size_squared);
            }
        }
    }

    // Uniformly distributed rotation (normalized 4D Gaussian).
    math::Quat rotation() {
        std::normal_distribution<float> normal;
        for (;;) {
            const math::Quat q{normal(engine_), normal(engine_), normal(engine_), normal(engine_)};
            if (math::length_squared(q) > 1e-4f) {
                return math::normalize(q);
            }
        }
    }
};

} // namespace bytee::tests
