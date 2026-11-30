cmake_minimum_required(VERSION 3.16)
project(tracker_core LANGUAGES CXX)

# C++17, no compiler-specific extensions (portable code).
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Treat common mistakes as visible warnings.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(${PROJECT_NAME}
  src/kalman_filter.cpp
  src/association.cpp
  src/track_manager.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen)

# Install headers + library and export the target, so tracker_ros (G9)
# can use it with find_package(tracker_core) + tracker_core::tracker_core.
install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_kalman_filter test/test_kalman_filter.cpp)
  target_link_libraries(test_kalman_filter ${PROJECT_NAME})
  ament_add_gtest(test_association test/test_association.cpp)
  target_link_libraries(test_association ${PROJECT_NAME})
  ament_add_gtest(test_track_manager test/test_track_manager.cpp)
  target_link_libraries(test_track_manager ${PROJECT_NAME})
endif()

ament_package()
