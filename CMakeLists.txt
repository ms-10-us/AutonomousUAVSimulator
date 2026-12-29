cmake_minimum_required(VERSION 3.16)
project(uav_sim VERSION 0.1.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON) # for clang-tidy
# ---- Options ----------------------------------------------------------------
option(SIM_BUILD_TESTS "Build unit tests" OFF)
option(SIM_BUILD_APP "Build the CLI executable" ON)
option(SIM_WERROR "Treat warnings as errors" OFF)
# ---- Dependencies -----------------------------------------------------------
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Boost 1.71 REQUIRED COMPONENTS system)
if(SIM_BUILD_TESTS)
find_package(GTest REQUIRED)
include(CTest)
enable_testing()
endif()
# ---- Shared compiler flags --------------------------------------------------
include(cmake/CompilerWarnings.cmake)
# ---- Subprojects ------------------------------------------------------------
add_subdirectory(src/math)
add_subdirectory(src/dynamics)
add_subdirectory(src/control)
add_subdirectory(src/estimation)
add_subdirectory(src/navigation)
add_subdirectory(src/plotting)  

if(SIM_BUILD_APP)
add_subdirectory(app)
endif()
if(SIM_BUILD_TESTS)
add_subdirectory(tests)
endif()