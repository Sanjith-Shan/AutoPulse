# GoogleTest suite for the steer by wire firmware. This mirrors the fetch approach used by
# tests/simulator so the pin is identical and reproducible. FetchContent dedupes by name,
# so when the root build has already declared googletest this reuses the same fetched copy
# rather than pulling it twice.

include(FetchContent)

set(FETCHCONTENT_QUIET ON)

# GoogleTest 1.14.0 is tagged v1.14.0 upstream, matching tests/simulator.
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
    GIT_SHALLOW ON
)

# Do not let GoogleTest override the parent project's compiler or CRT settings.
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)

FetchContent_MakeAvailable(googletest)

add_executable(firmware_tests test_sbw.cpp)

target_link_libraries(firmware_tests PRIVATE sbw GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(firmware_tests)
