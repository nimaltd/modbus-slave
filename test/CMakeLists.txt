# The host tests, a CMake project of their own: python test/run_tests.py builds
# and runs them. The CMakeLists.txt at the top of the repository is the one for
# your application, and has nothing of the tests.
cmake_minimum_required(VERSION 3.16)
project(mbs_tests LANGUAGES C)
enable_testing()

# Unity is vendored in test/unity. It is third party code, so it is built as its
# own target and is deliberately left out of this project's -Werror.
add_library(unity STATIC unity/unity.c)
target_include_directories(unity PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/unity)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    set(MBS_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wundef -Wformat -Wformat-security)
endif()

# mbs as the tests build it. The stub main.h stands in for your project's. The test
# file has the UART, the bus and the clock.
function(mbs_suite name)
    add_executable(test_${name} test_mbs.c ../src/mbs.c)
    target_include_directories(test_${name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
        ${CMAKE_CURRENT_SOURCE_DIR}/stub)
    target_compile_features(test_${name} PRIVATE c_std_11)
    target_compile_options(test_${name} PRIVATE ${MBS_WARNINGS})
    target_compile_definitions(test_${name} PRIVATE ${ARGN})
    target_link_libraries(test_${name} PRIVATE unity)
    add_test(NAME ${name} COMMAND test_${name})
endfunction()

# mbs_config.h as it ships, on a UART with a FIFO.
mbs_suite(mbs)

# On a UART without one, as the older families have it.
mbs_suite(mbs_no_fifo STUB_NO_FIFO)

# By DMA. Defining the guard of mbs_config.h skips that file.
mbs_suite(mbs_dma MBS_CONFIG_H MBS_TRANSFER=MBS_TRANSFER_DMA)
