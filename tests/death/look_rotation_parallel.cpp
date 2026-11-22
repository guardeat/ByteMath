// look_rotation cannot build a frame when up is parallel to forward.

#include <bytee/math/mat.hpp>

int main() {
    volatile float one = 1.0f;
    const bytee::math::Quat q = bytee::math::look_rotation({0.0f, one, 0.0f});
    return static_cast<int>(q.w);
}
