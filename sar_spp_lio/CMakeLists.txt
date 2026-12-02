cmake_minimum_required(VERSION 3.8)
cmake_policy(SET CMP0144 NEW)

project(sar_spp_lio)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
    
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3 -march=native)
endif()
    
# Feature toggles
option(ENABLE_TENSORRT_VIO "Build SuperPoint/LightGlue TensorRT frontend" OFF)
    
# Core Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
    
# Optional TensorRT & CUDA
if(ENABLE_TENSORRT_VIO)
  find_package(CUDAToolkit REQUIRED)
  find_path(TENSORRT_INCLUDE_DIR NvInfer.h PATHS /usr/include /usr/local/cuda/include)
  find_library(TENSORRT_LIBRARY nvinfer PATHS /usr/lib/x86_64-linux-gnu /usr/local/cuda/lib64)

  if(NOT TENSORRT_INCLUDE_DIR OR NOT TENSORRT_LIBRARY)
    message(FATAL_ERROR "TensorRT (NvInfer) not found!")
  endif()
  add_compile_definitions(USE_TENSORRT_VIO)
endif()
    
# Executable Targets
add_executable(sar_spp_lio
  src/sar_spp_lio.cpp
  src/ieskf.cpp
  src/ivox.cpp
  src/lidar_processor.cpp
)
    
target_include_directories(sar_spp_lio PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
    
if(ENABLE_TENSORRT_VIO)
  target_include_directories(sar_spp_lio PRIVATE
    ${TENSORRT_INCLUDE_DIR}
  )
  target_link_libraries(sar_spp_lio
    CUDA::cudart
    ${TENSORRT_LIBRARY}
  )
endif()

target_compile_features(sar_spp_lio PUBLIC cxx_std_17)

ament_target_dependencies(sar_spp_lio
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  px4_msgs
  tf2_ros
  cv_bridge
  PCL
)

target_link_libraries(sar_spp_lio
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
)

install(TARGETS sar_spp_lio
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
