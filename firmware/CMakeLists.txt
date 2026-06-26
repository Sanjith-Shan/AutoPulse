# Steer by wire firmware. Builds the sbw static library from the control, safety, and pid
# sources under the strict flags the contract requires, a host runner that closes the loop
# against a plant model, and the GoogleTest suite. The library and its includes are
# exported so the C++ simulator and the tests can link against the same objects.
#
# This file works both standalone via cmake -S firmware and when the root build pulls it in
# with add_subdirectory. Calling project() here enables the C language in either case.
cmake_minimum_required(VERSION 3.16)
project(sbw_firmware LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# The strict flag set. -Wconversion is deliberate. The firmware must not narrow integers
# implicitly, since a silently truncated steering value is a safety hazard.
set(SBW_STRICT_FLAGS -std=c11 -Wall -Wextra -Wpedantic -Werror -Wconversion)

add_library(sbw STATIC
    src/sbw_pid.c
    src/sbw_control.c
    src/sbw_safety.c
    src/sbw_ecu.c
)

target_include_directories(sbw PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_options(sbw PRIVATE ${SBW_STRICT_FLAGS})
set_target_properties(sbw PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Host runner. Free to use stdio and the math library, unlike the firmware sources.
add_executable(sbw_host host/sbw_sim_main.c)
target_link_libraries(sbw_host PRIVATE sbw)
if(NOT WIN32)
    target_link_libraries(sbw_host PRIVATE m)
endif()

option(SBW_BUILD_TESTS "Build the steer by wire unit tests" ON)
if(SBW_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
