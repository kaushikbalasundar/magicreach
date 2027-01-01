cmake_minimum_required(VERSION 3.20)
project(magicreach_ros VERSION 0.3.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(magicreach_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(coal REQUIRED)
find_package(trac_ik_lib REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(nlohmann_json REQUIRED)

# Link the single-source-of-truth pure C++20 core library from ../cpp
set(MAGICREACH_CPP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../cpp")
add_library(magicreach_core_ros STATIC
  ${MAGICREACH_CPP_DIR}/src/backends/pinocchio_model.cpp
  ${MAGICREACH_CPP_DIR}/src/backends/coal_collision.cpp
  ${MAGICREACH_CPP_DIR}/src/backends/trac_ik_solver.cpp
  ${MAGICREACH_CPP_DIR}/src/core/velocity_polytope.cpp
  ${MAGICREACH_CPP_DIR}/src/core/axial_spin.cpp
  ${MAGICREACH_CPP_DIR}/src/core/workspace_sampler.cpp
  ${MAGICREACH_CPP_DIR}/src/core/volume_solver.cpp
  ${MAGICREACH_CPP_DIR}/src/core/workpiece_reach.cpp
  ${MAGICREACH_CPP_DIR}/src/core/base_placement.cpp
  ${MAGICREACH_CPP_DIR}/src/app/robot_catalog.cpp
  ${MAGICREACH_CPP_DIR}/src/app/workspace_service.cpp
  ${MAGICREACH_CPP_DIR}/src/app/config_optimizer.cpp
  ${MAGICREACH_CPP_DIR}/src/app/decision_brief.cpp
  ${MAGICREACH_CPP_DIR}/src/app/json_codec.cpp
  ${MAGICREACH_CPP_DIR}/src/app/map_exporter.cpp
)
target_include_directories(magicreach_core_ros PUBLIC "${MAGICREACH_CPP_DIR}/include")
target_link_libraries(magicreach_core_ros
  PUBLIC
    Eigen3::Eigen
    pinocchio::pinocchio
    coal::coal
    trac_ik_lib::trac_ik
    kdl_parser::kdl_parser
    orocos-kdl
    nlohmann_json::nlohmann_json
)
target_compile_options(magicreach_core_ros PRIVATE -Wall -Wextra -Wno-deprecated-declarations)

add_library(magicreach_ros_adapters STATIC
  src/ros_conversions.cpp
  src/visualization_builders.cpp
)
target_include_directories(magicreach_ros_adapters
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    "${MAGICREACH_CPP_DIR}/include"
)
target_link_libraries(magicreach_ros_adapters
  PUBLIC
    magicreach_core_ros
    ${magicreach_interfaces_TARGETS}
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${visualization_msgs_TARGETS}
    tf2_ros::tf2_ros
    ${tf2_msgs_TARGETS}
    interactive_markers::interactive_markers
)
target_compile_options(magicreach_ros_adapters PRIVATE -Wall -Wextra -Wno-deprecated-declarations)

add_executable(workspace_node src/workspace_node.cpp)
target_link_libraries(workspace_node PRIVATE magicreach_ros_adapters)
target_compile_options(workspace_node PRIVATE -Wall -Wextra -Wno-deprecated-declarations)

install(TARGETS workspace_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

# Register package://magicreach_meshes/... so native RViz2 resolves all 12 robot CAD meshes
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/magicreach_meshes_marker" "")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/magicreach_meshes_marker"
  DESTINATION share/ament_index/resource_index/packages
  RENAME magicreach_meshes)
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../public/meshes/"
  DESTINATION share/magicreach_meshes)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ros_adapters test/test_ros_adapters.cpp)
  target_link_libraries(test_ros_adapters magicreach_ros_adapters)
endif()

ament_package()
