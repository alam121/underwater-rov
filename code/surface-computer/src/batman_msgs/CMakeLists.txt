cmake_minimum_required(VERSION 3.8)
project(batman_msgs)

# 1. Basic compiler settings (good practice)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 2. Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# 3. Generate interfaces (Messages)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/InPacket.msg"
  "msg/OutPacket.msg"
  "msg/JoystickInput.msg"
  "msg/PIDPacket.msg"
  "msg/PIDStatus.msg"
  "msg/SetpointPacket.msg"
  DEPENDENCIES std_msgs
)

# 4. Export dependencies
ament_export_dependencies(rosidl_default_runtime)

# 5. Package
ament_package()