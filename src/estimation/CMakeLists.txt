add_library(sim_estimation STATIC
    src/ComplementaryFilter.cpp
)
add_library(sim::estimation_est ALIAS sim_estimation)

target_include_directories(sim_estimation
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(sim_estimation
    PUBLIC
        sim::math
        sim::dynamics
)

target_compile_features(sim_estimation PUBLIC cxx_std_20)
sim_apply_warnings(sim_estimation)