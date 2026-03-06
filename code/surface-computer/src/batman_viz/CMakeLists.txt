cmake_minimum_required(VERSION 3.8)
project(batman_viz)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

set(_install_dirs meshes models rviz src)
foreach(_d IN LISTS _install_dirs)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${_d}")
    install(DIRECTORY ${_d} DESTINATION share/${PROJECT_NAME})
  else()
    message(STATUS "Skipping install of missing directory: ${_d}")
  endif()
endforeach()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
