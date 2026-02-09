cmake_minimum_required(VERSION 3.8)
project(crane_control)

# Compiler warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(realtime_tools REQUIRED)

# Thruster manager library / component
add_library(crane_control SHARED
  src/thruster_model.cpp
  src/thruster_allocator.cpp
  src/thruster_manager.cpp
)

target_include_directories(crane_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(crane_control
  rclcpp
  rclcpp_lifecycle
  rclcpp_components
  urdf
  tf2_ros
  sensor_msgs
  geometry_msgs
  mavros_msgs
  nav_msgs
  kdl_parser
  rcl_interfaces
  realtime_tools
)

target_link_libraries(${PROJECT_NAME} yaml-cpp)

# Register component node
rclcpp_components_register_node(crane_control
  PLUGIN "crane_control::ThrusterManager"
  EXECUTABLE thruster_manager
)

# Install
install(
  TARGETS
    crane_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

# Export
ament_export_libraries(crane_control)
ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  rclcpp_components
)

ament_package()
