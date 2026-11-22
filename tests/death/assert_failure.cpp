// A failing BYTEE_MATH_ASSERT reports the condition, the message and the location, then aborts.

#include <bytee/math/config.hpp>

int main() {
    const int index = 7;
    BYTEE_MATH_ASSERT(index < 4, "index out of range");
    return 0;
}
