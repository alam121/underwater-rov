cmake_minimum_required(VERSION 3.10)
project(batman_interface)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_compile_options(-Wall -Wextra -Wpedantic)

# Optimization flags for Release builds
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -march=native -flto")
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# 1. Find the new shared packet library
find_package(batman_packet REQUIRED)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(batman_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_srvs REQUIRED)
find_package(fmt REQUIRED)

# Component library
add_library(${PROJECT_NAME}_component SHARED
  src/batman_interface_component.cpp
  src/udp_server.cpp
)

# 2. CRITICAL FIX: Add 'batman_packet' to this list so include dirs are inherited
ament_target_dependencies(${PROJECT_NAME}_component
  rclcpp
  rclcpp_components
  batman_msgs
  sensor_msgs
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
  std_srvs
  batman_packet  # <--- Added here
)

# 3. Link the packet library (keep this to link the interface target)
target_link_libraries(${PROJECT_NAME}_component
  fmt::fmt
  batman_packet::batman_packet
)

target_include_directories(${PROJECT_NAME}_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

rclcpp_components_register_nodes(${PROJECT_NAME}_component "batman::BatmanInterfaceComponent")

# Standalone executable
add_executable(${PROJECT_NAME}_node
  src/batman_interface_node.cpp
)

target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}_component
)

ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}_component
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()