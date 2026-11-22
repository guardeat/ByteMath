# User-facing build options. See docs/architecture.md §7.

set(BYTEE_MATH_ASSERTS "AUTO" CACHE STRING "BYTEE_MATH_ASSERT: AUTO (unless NDEBUG), ON, OFF")
set_property(CACHE BYTEE_MATH_ASSERTS PROPERTY STRINGS AUTO ON OFF)
if(NOT BYTEE_MATH_ASSERTS MATCHES "^(AUTO|ON|OFF)$")
    message(FATAL_ERROR "BYTEE_MATH_ASSERTS='${BYTEE_MATH_ASSERTS}' is invalid. Valid values: AUTO, ON, OFF")
endif()

option(BYTEE_MATH_WARNINGS_AS_ERRORS "Treat warnings as errors in ByteMath targets (tests, benchmarks)" ON)
option(BYTEE_MATH_LTO "Link-time optimization for Release builds" ${PROJECT_IS_TOP_LEVEL})
option(BYTEE_MATH_BUILD_TESTS "Build ByteMath tests" ${PROJECT_IS_TOP_LEVEL})
option(BYTEE_MATH_BUILD_BENCHMARKS "Build ByteMath micro-benchmarks" ${PROJECT_IS_TOP_LEVEL})

set(BYTEE_MATH_SANITIZE "" CACHE STRING "Sanitizer for top-level builds: address (ASan+UBSan) or thread (TSan)")
set_property(CACHE BYTEE_MATH_SANITIZE PROPERTY STRINGS "" address thread)
if(NOT BYTEE_MATH_SANITIZE MATCHES "^(|address|thread)$")
    message(FATAL_ERROR "BYTEE_MATH_SANITIZE='${BYTEE_MATH_SANITIZE}' is invalid. Valid values: address, thread")
endif()
