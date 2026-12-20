add_executable(test_vec3 test_vec3.cpp)
target_link_libraries(test_vec3 PRIVATE sim::math GTest::gtest_main)
sim_apply_warnings(test_vec3)
add_test(NAME vec3 COMMAND test_vec3)

add_executable(test_rotation test_rotation.cpp)
target_link_libraries(test_rotation PRIVATE sim::math GTest::gtest_main)
sim_apply_warnings(test_rotation)
add_test(NAME vec3 COMMAND test_rotation)

add_executable(test_quaternion test_quaternion.cpp)
target_link_libraries(test_quaternion PRIVATE sim::math GTest::gtest_main)
sim_apply_warnings(test_quaternion)
add_test(NAME vec3 COMMAND test_quaternion)

add_executable(test_pid test_pid.cpp)
target_link_libraries(test_pid PRIVATE sim::math GTest::gtest_main)
sim_apply_warnings(test_pid)
add_test(NAME vec3 COMMAND test_pid)