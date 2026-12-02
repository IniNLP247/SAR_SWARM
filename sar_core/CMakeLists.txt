cmake_minimum_required(VERSION 3.8)
project(sar_core)

set(CMAKE_CXX_STANDARD 17)
SET(CMAKE_CXX_STANDARD_REQUIRED ON)
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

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
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(cv_bridge REQUIRED)

if(OpenMP_CXX_FOUND)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)

add_library(sar_lio_core
  src/ikd_Tree.cpp
  src/imu_processor.cpp
  src/ieskf.cpp
  src/lidar_processor.cpp
  src/visual_processor.cpp
)

target_link_libraries(sar_lio_core
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
  ${OpenCV_LIBS}
)

ament_target_dependencies(sar_lio_core
  rclcpp
  sensor_msgs
  geometry_msgs
  px4_msgs
  pcl_conversions
)

add_executable(sar_livo_node src/sar_livo_node.cpp)
target_link_libraries(sar_livo_node
  sar_lio_core
  ${PCL_LIBRARIES}
  Eigen3::Eigen
)

ament_target_dependencies(sar_livo_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  px4_msgs
  pcl_conversions
  cv_bridge
 )

install(TARGETS
  sar_lio_core
  sar_livo_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()