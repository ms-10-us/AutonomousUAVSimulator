add_executable(sim_app main.cpp)
target_link_libraries(sim_app PRIVATE sim::math sim::dynamics sim::control sim::estimation_est sim::navigation sim::plotting sim::visualization)
target_compile_features(sim_app PRIVATE cxx_std_20)
sim_apply_warnings(sim_app)