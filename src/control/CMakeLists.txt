add_library(sim_control STATIC
    src/AttitudeController.cpp
    src/PositionController.cpp
)
add_library(sim::control ALIAS sim_control)

target_include_directories(sim_control
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(sim_control
    PUBLIC
        sim::math
        sim::dynamics
)

target_compile_features(sim_control PUBLIC cxx_std_20)
sim_apply_warnings(sim_control)