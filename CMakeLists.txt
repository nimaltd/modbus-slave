cmake_minimum_required(VERSION 3.16)

# For a CMake project that does not use libnima. In your CMakeLists.txt:
#
#   add_subdirectory(modbus-slave)
#   target_link_libraries(${CMAKE_PROJECT_NAME} nimaltd::mbs)
#
# INTERFACE on purpose, the same kind of target libnima writes: mbs.c is
# compiled as part of your own target, so it finds main.h and the HAL with your
# include paths and defines. The host tests are a project of their own, in test/.

add_library(mbs_lib INTERFACE)
add_library(nimaltd::mbs ALIAS mbs_lib)

target_sources(mbs_lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src/mbs.c)
target_include_directories(mbs_lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(mbs_lib INTERFACE c_std_11)
