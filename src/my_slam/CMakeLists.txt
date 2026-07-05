cmake_minimum_required(VERSION 3.8)
project(my_slam)

# This package builds a ROS-independent SLAM core first. ROS executables will be
# added only after the core mapping pipeline has deterministic unit tests.
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FrontendDebug.msg"
  DEPENDENCIES builtin_interfaces
)

add_library(my_slam_core
  src/core/correlative_matcher.cpp
  src/core/frontend.cpp
  src/core/global_map_builder.cpp
  src/core/laser_scan.cpp
  src/core/loop_closure_detector.cpp
  src/core/occupancy_grid.cpp
  src/core/pose_graph_optimizer.cpp
  src/core/ray_caster.cpp
  src/core/scan_inserter.cpp
  src/core/se2.cpp
  src/core/slam_system.cpp
  src/core/submap_collection.cpp
)

target_compile_features(my_slam_core PUBLIC cxx_std_17)
target_include_directories(my_slam_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(my_slam_core PUBLIC Eigen3::Eigen)

# The executable contains message/TF conversion only. All mapping behaviour is
# linked from the independently tested my_slam_core library.
add_executable(slam_node src/ros/slam_node.cpp)
target_compile_features(slam_node PUBLIC cxx_std_17)
target_link_libraries(slam_node my_slam_core)
ament_target_dependencies(slam_node
  builtin_interfaces
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  tf2
  tf2_ros
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(slam_node "${cpp_typesupport_target}")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_se2 test/test_se2.cpp)
  target_link_libraries(test_se2 my_slam_core)

  ament_add_gtest(test_laser_scan test/test_laser_scan.cpp)
  target_link_libraries(test_laser_scan my_slam_core)

  ament_add_gtest(test_occupancy_grid test/test_occupancy_grid.cpp)
  target_link_libraries(test_occupancy_grid my_slam_core)

  ament_add_gtest(test_ray_caster test/test_ray_caster.cpp)
  target_link_libraries(test_ray_caster my_slam_core)

  ament_add_gtest(test_scan_inserter test/test_scan_inserter.cpp)
  target_link_libraries(test_scan_inserter my_slam_core)

  ament_add_gtest(test_slam_system test/test_slam_system.cpp)
  target_link_libraries(test_slam_system my_slam_core)

  ament_add_gtest(test_correlative_matcher test/test_correlative_matcher.cpp)
  target_link_libraries(test_correlative_matcher my_slam_core)

  ament_add_gtest(test_frontend test/test_frontend.cpp)
  target_link_libraries(test_frontend my_slam_core)

  ament_add_gtest(test_submap_collection test/test_submap_collection.cpp)
  target_link_libraries(test_submap_collection my_slam_core)

  ament_add_gtest(test_global_map_builder test/test_global_map_builder.cpp)
  target_link_libraries(test_global_map_builder my_slam_core)

  ament_add_gtest(test_loop_closure_detector test/test_loop_closure_detector.cpp)
  target_link_libraries(test_loop_closure_detector my_slam_core)

  ament_add_gtest(test_loop_closure_validator test/test_loop_closure_validator.cpp)
  target_link_libraries(test_loop_closure_validator my_slam_core)

  ament_add_gtest(test_pose_graph_optimizer test/test_pose_graph_optimizer.cpp)
  target_link_libraries(test_pose_graph_optimizer my_slam_core)
endif()

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS my_slam_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(
  TARGETS slam_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/frontend_debug_monitor.py
    scripts/frontend_debug_report.py
    scripts/session_control_console.py
    scripts/session_log_viewer.py
    scripts/session_status_panel.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# Export the core library so future offline tools and the ROS adapter can link
# against the exact same implementation.
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_export_dependencies(rosidl_default_runtime)

ament_package()
