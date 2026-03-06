cmake_minimum_required(VERSION 3.8)
project(batman_packet)

find_package(ament_cmake REQUIRED)

# 1. Define the header-only library
add_library(${PROJECT_NAME} INTERFACE)

# 2. Define where headers are found (Build vs Install)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# 3. Install the header files
install(DIRECTORY include/batman DESTINATION include)

# 4. Install the Target (CRITICAL STEP MISSING BEFORE)
# This tells CMake to track this library in the "batman_packet" export set
install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  INCLUDES DESTINATION include
)

# 5. Generate the CMake target file for other packages to import
install(
  EXPORT ${PROJECT_NAME}
  FILE ${PROJECT_NAME}Targets.cmake
  NAMESPACE batman_packet::
  DESTINATION share/${PROJECT_NAME}/cmake
)

# 6. Tell ament to include the generated targets file
ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

ament_package()