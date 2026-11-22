// Indexing a vector past its last component is a programmer error.

#include <bytee/math/vec.hpp>

int main() {
    volatile std::size_t index = 3;
    const bytee::math::Vec3 v{1.0f, 2.0f, 3.0f};
    return static_cast<int>(v[index]);
}
