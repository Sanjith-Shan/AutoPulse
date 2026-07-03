# GoogleTest suite for the simulator library. Fetched with FetchContent and pinned
# to a release tag so the build is reproducible. A network fetch is acceptable. When
# the machine is offline the parent build still succeeds because the root CMakeLists
# only adds this directory when it exists, and this file is what pulls GoogleTest.

include(FetchContent)

# Keep the fetch quiet unless a developer opts back in.
set(FETCHCONTENT_QUIET ON)

# GoogleTest 1.14.0 is tagged v1.14.0 upstream. The older release-1.x.y tag naming
# was retired after 1.12.1, so v1.14.0 is the correct pin for this release.
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
    GIT_SHALLOW ON
)

# Do not let GoogleTest override the parent project's compiler or CRT settings.
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)

FetchContent_MakeAvailable(googletest)

add_executable(simulator_tests test_ecus.cpp)

target_link_libraries(simulator_tests PRIVATE autopulse_sim GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(simulator_tests)
