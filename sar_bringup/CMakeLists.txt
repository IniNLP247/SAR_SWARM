cmake_minimum_required(VERSION 3.8)
project(sar_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# Install launch files and scripts
install(DIRECTORY
  launch
  scripts
  rviz
  urdf
  DESTINATION share/${PROJECT_NAME}
)

# Install Python scripts as ROS2 executables
install(PROGRAMS
  scripts/hitl_bridges.py
  scripts/gcs_heartbeat.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
