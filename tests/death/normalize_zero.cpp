// Normalizing a zero-length vector is a programmer error.

#include <bytee/math/vec.hpp>

int main() {
    volatile float zero = 0.0f;
    const bytee::math::Vec3 v{zero, zero, zero};
    return static_cast<int>(bytee::math::normalize(v).x);
}
