add_library(sim_navigation STATIC
    src/WaypointManager.cpp
    src/Navigator.cpp
)
add_library(sim::navigation ALIAS sim_navigation)

target_include_directories(sim_navigation
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(sim_navigation
    PUBLIC
        sim::math
        sim::control
        sim::estimation_est
)

target_compile_features(sim_navigation PUBLIC cxx_std_20)
sim_apply_warnings(sim_navigation)