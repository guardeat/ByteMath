#pragma once

// Build switches and BYTEE_MATH_ASSERT.
//
// Asserts are on unless NDEBUG is defined (Debug builds), or forced with BYTEE_MATH_ENABLE_ASSERTS /
// BYTEE_MATH_DISABLE_ASSERTS (CMake: BYTEE_MATH_ASSERTS = AUTO / ON / OFF). Every translation unit of a program must
// use the same setting.
//
// Messages are plain string literals: the math headers are included almost everywhere, so they stay free of
// <format>.

#include <cstdio>
#include <cstdlib>
#include <source_location>

#if defined(BYTEE_MATH_ENABLE_ASSERTS) && defined(BYTEE_MATH_DISABLE_ASSERTS)
    #error "BYTEE_MATH_ENABLE_ASSERTS and BYTEE_MATH_DISABLE_ASSERTS are both defined"
#endif
#if !defined(BYTEE_MATH_ENABLE_ASSERTS) && !defined(BYTEE_MATH_DISABLE_ASSERTS) && !defined(NDEBUG)
    #define BYTEE_MATH_ENABLE_ASSERTS
#endif

namespace bytee::math::detail {

// Prints the failed condition, message and location to stderr, then aborts. Not constexpr: reaching it during
// constant evaluation makes the expression non-constant, so a failing assert there is a compile error.
[[noreturn]] inline void assert_failed(const char* expression, const char* message,
                                       const std::source_location& location) noexcept {
    std::fprintf(stderr, "[bytee::math][assert] %s:%u: in '%s'\n  condition: %s\n  message:   %s\n",
                 location.file_name(), static_cast<unsigned>(location.line()), location.function_name(), expression,
                 message);
    std::fflush(stderr);
#if defined(_MSC_VER)
    // The report above says everything: no CRT message box or error-reporting dialog (they block unattended runs).
    _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif
    std::abort();
}

} // namespace bytee::math::detail

// BYTEE_MATH_ASSERT(condition, "message")
//
// For programmer errors only. When disabled, the condition is not evaluated.
#if defined(BYTEE_MATH_ENABLE_ASSERTS)
    #define BYTEE_MATH_ASSERT(condition, message)                                                                      \
        do {                                                                                                           \
            if (!(condition)) [[unlikely]] {                                                                           \
                ::bytee::math::detail::assert_failed(#condition, message, std::source_location::current());            \
            }                                                                                                          \
        } while (false)
#else
    #define BYTEE_MATH_ASSERT(condition, message)                                                                      \
        do {                                                                                                           \
            static_cast<void>(sizeof((condition) ? 0 : 0));                                                            \
            static_cast<void>(sizeof(message));                                                                        \
        } while (false)
#endif
