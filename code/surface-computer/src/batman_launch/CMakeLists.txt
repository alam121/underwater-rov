cmake_minimum_required(VERSION 3.10)
project(batman_launch)

find_package(ament_cmake REQUIRED)
# Ensure MAVROS is available at configure time for launch/runtime checks
# find_package(mavros REQUIRED)
# find_package(learning_tf2_cpp)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

# Install scripts with executable permissions
install(DIRECTORY scripts
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS)

# Install config files
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

 
endif()

ament_package()
