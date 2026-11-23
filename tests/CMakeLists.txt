bytee_math_fetch_doctest()

add_executable(bytee_math_tests
    main.cpp
    test_config.cpp
    test_config_disabled.cpp
    test_mat.cpp
    test_projection.cpp
    test_quat.cpp
    test_scalar.cpp
    test_transform.cpp
    test_vec.cpp
)
target_include_directories(bytee_math_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(bytee_math_tests PRIVATE bytee::math bytee_math_doctest)
bytee_math_configure_target(bytee_math_tests)
add_test(NAME bytee_math_tests COMMAND bytee_math_tests)

# Death tests: the program must abort with the expected report (asserts compiled in).
function(bytee_math_add_death_test name source expected)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE bytee::math)
    target_compile_definitions(${name} PRIVATE BYTEE_MATH_ENABLE_ASSERTS)
    bytee_math_configure_target(${name})
    add_test(NAME ${name}
        COMMAND "${CMAKE_COMMAND}" "-DEXECUTABLE=$<TARGET_FILE:${name}>" "-DEXPECTED=${expected}"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/death/expect_abort.cmake"
    )
endfunction()

bytee_math_add_death_test(bytee_math_assert_failure death/assert_failure.cpp
    "tests[/\\\\]death[/\\\\]assert_failure.cpp:7: in '[^']*main[^']*'.*condition: index < 4.*message:   index out of range")
bytee_math_add_death_test(bytee_math_normalize_zero death/normalize_zero.cpp
    "condition: size > 0.0f.*message:   normalize: zero-length vector")
bytee_math_add_death_test(bytee_math_index_out_of_range death/index_out_of_range.cpp
    "condition: index < 3.*message:   Vec3 index out of range")
bytee_math_add_death_test(bytee_math_singular_inverse death/singular_inverse.cpp
    "condition: det != 0.0f.*message:   inverse: singular matrix")
bytee_math_add_death_test(bytee_math_look_rotation_parallel death/look_rotation_parallel.cpp
    "message:   look_rotation / look_to: up is parallel to forward")
bytee_math_add_death_test(bytee_math_look_to_parallel death/look_to_parallel.cpp
    "message:   look_rotation / look_to: up is parallel to forward")
