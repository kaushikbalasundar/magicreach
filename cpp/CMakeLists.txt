cmake_minimum_required(VERSION 3.20)
project(magicreach_cpp VERSION 0.3.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(coal REQUIRED)
find_package(trac_ik_lib REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)
find_package(GTest REQUIRED)

# Pure domain & off-the-shelf backend library (Pinocchio + TRAC-IK + Coal)
add_library(magicreach_core STATIC
  src/backends/pinocchio_model.cpp
  src/backends/coal_collision.cpp
  src/backends/trac_ik_solver.cpp
  src/core/velocity_polytope.cpp
  src/core/axial_spin.cpp
  src/core/workspace_sampler.cpp
  src/core/volume_solver.cpp
  src/core/workpiece_reach.cpp
  src/core/base_placement.cpp
  src/app/robot_catalog.cpp
  src/app/workspace_service.cpp
  src/app/config_optimizer.cpp
  src/app/decision_brief.cpp
  src/app/json_codec.cpp
  src/app/map_exporter.cpp
)

target_include_directories(magicreach_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(magicreach_core
  PUBLIC
    Eigen3::Eigen
    pinocchio::pinocchio
    coal::coal
    trac_ik_lib::trac_ik
    kdl_parser::kdl_parser
    orocos-kdl
    nlohmann_json::nlohmann_json
    Threads::Threads
)

target_compile_options(magicreach_core PRIVATE
  -Wall -Wextra -Wpedantic
  -Wno-deprecated-declarations
)

# Standalone native C++20 headless CLI
add_executable(magicreach_cli apps/cli/main.cpp)
target_link_libraries(magicreach_cli PRIVATE magicreach_core)
target_compile_options(magicreach_cli PRIVATE -Wall -Wextra -Wpedantic)

# GoogleTest suite
enable_testing()
add_executable(magicreach_tests
  tests/test_backends.cpp
  tests/test_workspace.cpp
)
target_link_libraries(magicreach_tests PRIVATE magicreach_core GTest::gtest_main)
target_compile_options(magicreach_tests PRIVATE -Wall -Wextra -Wpedantic)

include(GoogleTest)
gtest_discover_tests(magicreach_tests)
