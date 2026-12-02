cmake_minimum_required(VERSION 3.8)
project(sar_simulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

add_library(px4_mag_fix_system SHARED
  src/px4_mag_fix_system.cpp
)
target_link_libraries(px4_mag_fix_system
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2-register
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)
install(TARGETS px4_mag_fix_system
  LIBRARY DESTINATION lib
)
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/px4_mag_fix.dsv")

# Install world files
install(DIRECTORY
  worlds
  models
  config
  scripts
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
