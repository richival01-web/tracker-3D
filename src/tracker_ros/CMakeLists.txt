cmake_minimum_required(VERSION 3.16)
project(tracker_ros LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(tracker_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Message <-> tracker_core conversions: pure functions, no rclcpp, so they
# can be unit-tested without starting ROS.
add_library(${PROJECT_NAME}_conversions STATIC src/conversions.cpp)
target_include_directories(${PROJECT_NAME}_conversions PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(${PROJECT_NAME}_conversions PUBLIC
  tracker_core::tracker_core
  ${builtin_interfaces_TARGETS}
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${vision_msgs_TARGETS}
  ${visualization_msgs_TARGETS})

add_executable(tracker_node src/tracker_node.cpp)
target_link_libraries(tracker_node ${PROJECT_NAME}_conversions rclcpp::rclcpp)

# ros2 run / launch look for executables in lib/<package>.
install(TARGETS tracker_node DESTINATION lib/${PROJECT_NAME})
# Launch file and RViz config, found with FindPackageShare('tracker_ros').
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions ${PROJECT_NAME}_conversions)
endif()

ament_package()
