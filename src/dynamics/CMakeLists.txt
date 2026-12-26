add_library(sim_dynamics STATIC
    src/DynamicsModel.cpp
    src/MotorModel.cpp
    src/Aerodynamics.cpp
)
add_library(sim::dynamics ALIAS sim_dynamics)

target_include_directories(sim_dynamics
    PUBLIC  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include>
)

target_link_libraries(sim_dynamics
    PUBLIC  sim::math
            Boost::boost          # header-only Odeint
)

target_compile_features(sim_dynamics PUBLIC cxx_std_20)
sim_apply_warnings(sim_dynamics)