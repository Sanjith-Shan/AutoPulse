# The simulation lives in a static library so that both the can_simulator executable
# and the GoogleTest suite can link against the same objects.
add_library(autopulse_sim STATIC
    src/vehicle.cpp
    src/transport.cpp
    src/ecus/motor_controller.cpp
    src/ecus/battery_management.cpp
    src/ecus/vehicle_control.cpp
    src/ecus/brake_system.cpp
    src/ecus/thermal_system.cpp
    src/ecus/steering_system.cpp
    src/diag/dtc.cpp
    src/diag/isotp.cpp
    src/diag/uds_server.cpp
)

# The steer by wire control firmware. The simulator instantiates it as a real ECU and
# runs its control law every physics step.
target_link_libraries(autopulse_sim PUBLIC sbw)

target_include_directories(autopulse_sim PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

set_target_properties(autopulse_sim PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(can_simulator src/main.cpp)
target_link_libraries(can_simulator PRIVATE autopulse_sim)

install(TARGETS can_simulator RUNTIME DESTINATION bin)
