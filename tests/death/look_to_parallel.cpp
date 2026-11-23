// look_to cannot build a view matrix when up is parallel to forward.

#include <bytee/math/projection.hpp>

int main() {
    volatile float one = 1.0f;
    const bytee::math::Mat4 view = bytee::math::look_to({}, {0.0f, -one, 0.0f});
    return static_cast<int>(view.columns[0].x);
}
