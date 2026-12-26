add_library(sim_math STATIC
src/Ve3.cpp
src/Quaternion.cpp
src/Rotation.cpp
src/Pid.cpp
)
add_library(sim::math ALIAS sim_math)
target_include_directories(sim_math
PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
$<INSTALL_INTERFACE:include>
)
target_link_libraries(sim_math PUBLIC Eigen3::Eigen)
target_compile_features(sim_math PUBLIC cxx_std_20)
sim_apply_warnings(sim_math)
