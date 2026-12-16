cmake_minimum_required(VERSION 3.8)
project(level_frame)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(level_frame_node src/level_frame_node.cpp)
target_include_directories(level_frame_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(level_frame_node rclcpp nav_msgs geometry_msgs std_msgs tf2_ros)
install(TARGETS level_frame_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_level_math test/test_level_math.cpp)
  target_include_directories(test_level_math PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

ament_package()
