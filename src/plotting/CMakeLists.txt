add_library(sim_plotting STATIC
    src/DataLogger.cpp
    src/ConsolePlotter.cpp
    src/SimulationPlotter.cpp
    src/LiveValues.cpp
)
add_library(sim::plotting ALIAS sim_plotting)

target_include_directories(sim_plotting
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(sim_plotting
    PUBLIC
        sim::math
        sim::control
        sim::dynamics
        sim::estimation_est
        sim::navigation
)

target_compile_features(sim_plotting PUBLIC cxx_std_20)
sim_apply_warnings(sim_plotting)