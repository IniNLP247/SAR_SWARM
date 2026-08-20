cmake_minimum_required(VERSION 3.8)
project(sar_core)

set(CMAKE_CXX_STANDARD 17)
SET(CMAKE_CXX_STANDARD_REQUIRED ON)

add_compile_options(-O3 -Wall -Wextra -Wpedantic)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)

if(OpenMP_CXX_FOUND)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

add_library(sar_lio_core
  src/ikd_Tree.cpp
  # src/imu_processor.cpp
  # src/ieskf.cpp
)

target_link_libraries(sar_lio_core
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
)

ament_target_dependencies(sar_lio_core
  rclcpp
  sensor_msgs
  geometry_msgs
  px4_msgs
  pcl_conversions
)

# add_executable(fast_lio_node src/fast_lio_node.cpp)
# target_link_libraries(fast_lio_node
#   sar_lio_core
#   ${PCL_LIBRARIES}
#   Eigen3::Eigen
# )
# 
# ament_target_dependencies(fast_lio_node
#   rclcpp
#   sensor_msgs
#   geometry_msgs
#   px4_msgs
#   pcl_conversions
# )

install(TARGETS
  sar_lio_core
  # fast_lio_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()