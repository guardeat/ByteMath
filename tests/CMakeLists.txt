bytee_math_fetch_doctest()

add_executable(bytee_math_tests
    main.cpp
    test_config.cpp
    test_config_disabled.cpp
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
