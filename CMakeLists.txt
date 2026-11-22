cmake_minimum_required(VERSION 3.25)

project(ByteMath
    VERSION 0.1.0
    DESCRIPTION "Header-only 3D math: vectors, quaternions, matrices, transforms (ByteEngine)"
    LANGUAGES CXX
)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

include(bytee_math_options)
include(bytee_math_compiler)
include(bytee_math_dependencies)

if(PROJECT_IS_TOP_LEVEL)
    if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
        set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
    endif()
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin")
    bytee_math_enable_sanitizers()
    bytee_math_add_format_targets()
endif()

# bytee::math — header-only.
add_library(bytee_math INTERFACE)
add_library(bytee::math ALIAS bytee_math)
target_include_directories(bytee_math INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(bytee_math INTERFACE cxx_std_23)
# <windows.h> min / max macros would break math::min / math::max.
target_compile_definitions(bytee_math INTERFACE $<$<PLATFORM_ID:Windows>:NOMINMAX>)
if(BYTEE_MATH_ASSERTS STREQUAL "ON")
    target_compile_definitions(bytee_math INTERFACE BYTEE_MATH_ENABLE_ASSERTS)
elseif(BYTEE_MATH_ASSERTS STREQUAL "OFF")
    target_compile_definitions(bytee_math INTERFACE BYTEE_MATH_DISABLE_ASSERTS)
endif()

if(BYTEE_MATH_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

if(BYTEE_MATH_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
