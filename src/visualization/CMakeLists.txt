add_library(sim_visualization STATIC
    src/Visualizer.cpp
)
add_library(sim::visualization ALIAS sim_visualization)

target_include_directories(sim_visualization
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(sim_visualization
    PUBLIC
        sim::math
        sim::control
        sim::dynamics
        sim::estimation_est
        sim::navigation
        matplotlib_cpp::matplotlib_cpp
)

target_compile_features(sim_visualization PUBLIC cxx_std_20)
sim_apply_warnings(sim_visualization)