// Disabled asserts do not evaluate their condition. This translation unit forces them off; it includes nothing else
// from the library (all translation units of a program must otherwise agree).

#if defined(BYTEE_MATH_ENABLE_ASSERTS)
    #undef BYTEE_MATH_ENABLE_ASSERTS
#endif
#define BYTEE_MATH_DISABLE_ASSERTS
#include <bytee/math/config.hpp>

#include <doctest/doctest.h>

TEST_CASE("Disabled asserts do not evaluate their condition") {
    int calls = 0;
    const auto count = [&calls] { return ++calls; };
    BYTEE_MATH_ASSERT(count() == 0, "message");
    CHECK(calls == 0);
}
