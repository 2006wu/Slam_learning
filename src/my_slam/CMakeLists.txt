cmake_minimum_required(VERSION 3.8)
project(my_slam)

option(MY_SLAM_CORE_ONLY "Build the SLAM library and its tests without ROS 2" OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(Eigen3 REQUIRED)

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

set(core_tests
  test_se2
  test_laser_scan
  test_occupancy_grid
  test_ray_caster
  test_scan_inserter
  test_slam_system
  test_correlative_matcher
  test_frontend
  test_submap_collection
  test_global_map_builder
  test_loop_closure_detector
  test_loop_closure_validator
  test_pose_graph_optimizer
)

if(MY_SLAM_CORE_ONLY)
  include(CTest)
  if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    foreach(test_name IN LISTS core_tests)
      add_executable(${test_name} test/${test_name}.cpp)
      target_link_libraries(${test_name} PRIVATE my_slam_core GTest::Main)
      add_test(NAME ${test_name} COMMAND ${test_name})
    endforeach()
  endif()
  return()
endif()

find_package(ament_cmake REQUIRED)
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
  foreach(test_name IN LISTS core_tests)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} my_slam_core)
  endforeach()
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
