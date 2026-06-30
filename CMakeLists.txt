cmake_minimum_required(VERSION 3.16)
project(AutoPulse VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Emitted for clangd and other tooling so editors resolve the include paths and the
# language standard the same way the real build does.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

option(AUTOPULSE_BUILD_TESTS "Build the C++ unit tests" ON)
option(AUTOPULSE_WERROR "Treat warnings as errors" OFF)
if(AUTOPULSE_WERROR)
    add_compile_options(-Werror)
endif()

# Steer by wire firmware. Provides the sbw static library that the simulator links.
# The firmware brings its own C language and its strict warning flags stay private to
# the library, so they do not leak into the C++ simulator build.
add_subdirectory(firmware)

add_subdirectory(simulator)

if(AUTOPULSE_BUILD_TESTS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/simulator/CMakeLists.txt")
    enable_testing()
    add_subdirectory(tests/simulator)
endif()
