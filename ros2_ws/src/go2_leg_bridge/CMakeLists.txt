cmake_minimum_required(VERSION 3.8)
project(go2_leg_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# ROS-free logic, shared by both executables and the unit tests.
add_library(go2_leg_bridge_core STATIC src/bridge_core.cpp)
target_include_directories(go2_leg_bridge_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(go2_leg_bridge_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(go2_leg_bridge_node_lib STATIC src/leg_bridge_node.cpp)
target_link_libraries(go2_leg_bridge_node_lib go2_leg_bridge_core)
ament_target_dependencies(go2_leg_bridge_node_lib rclcpp geometry_msgs std_msgs std_srvs)

# Fake SDK: always built. Moves nothing; records the calls.
add_executable(go2_leg_bridge_fake src/main_fake.cpp)
target_link_libraries(go2_leg_bridge_fake go2_leg_bridge_node_lib)
install(TARGETS go2_leg_bridge_fake DESTINATION lib/${PROJECT_NAME})

# Real SDK: only when Unitree SDK2 is installed (default prefixes /usr/local and /opt/unitree_robotics).
option(GO2_LEG_BRIDGE_REQUIRE_SDK "Fail if unitree_sdk2 is not found" OFF)
find_package(unitree_sdk2 QUIET PATHS /opt/unitree_robotics /usr/local)
if(unitree_sdk2_FOUND)
  message(STATUS "go2_leg_bridge: unitree_sdk2 found (${unitree_sdk2_DIR}): building go2_leg_bridge_node")
  add_executable(go2_leg_bridge_node src/main_sdk.cpp src/sdk_sport_api.cpp)
  target_link_libraries(go2_leg_bridge_node go2_leg_bridge_node_lib unitree_sdk2)
  # Pin the SDK's own CycloneDDS 0.10.2 (libddsc.so.0) with DT_RPATH, which wins over LD_LIBRARY_PATH:
  # a ROS install with rmw_cyclonedds_cpp also ships a libddsc.so.0 in /opt/ros/<distro>/lib.
  get_filename_component(_sdk_libdir "${unitree_sdk2_DIR}/../.." ABSOLUTE)
  set_target_properties(go2_leg_bridge_node PROPERTIES
    INSTALL_RPATH "${_sdk_libdir}" BUILD_RPATH "${_sdk_libdir}")
  target_link_options(go2_leg_bridge_node PRIVATE "-Wl,--disable-new-dtags")
  install(TARGETS go2_leg_bridge_node DESTINATION lib/${PROJECT_NAME})
elseif(GO2_LEG_BRIDGE_REQUIRE_SDK)
  message(FATAL_ERROR "go2_leg_bridge: unitree_sdk2 not found and GO2_LEG_BRIDGE_REQUIRE_SDK=ON")
else()
  message(WARNING "go2_leg_bridge: unitree_sdk2 not found: only go2_leg_bridge_fake is built")
endif()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bridge_core test/test_bridge_core.cpp)
  target_link_libraries(test_bridge_core go2_leg_bridge_core)
endif()

ament_package()
