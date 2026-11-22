// Inverting a singular matrix is a programmer error (try_inverse is the checked variant).

#include <bytee/math/mat.hpp>

int main() {
    volatile float zero = 0.0f;
    const bytee::math::Mat4 m = bytee::math::scale_matrix({1.0f, zero, 1.0f});
    return static_cast<int>(bytee::math::inverse(m).columns[0].x);
}
