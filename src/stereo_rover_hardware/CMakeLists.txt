cmake_minimum_required(VERSION 3.8)
project(stereo_rover_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

add_library(stereo_rover_hardware SHARED
  src/stereo_rover_system.cpp
  src/arduino_comms.cpp
)
target_include_directories(stereo_rover_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(stereo_rover_hardware
  rclcpp
  hardware_interface
  pluginlib
)

pluginlib_export_plugin_description_file(hardware_interface stereo_rover_hardware.xml)

install(TARGETS stereo_rover_hardware
  DESTINATION lib
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES stereo_rover_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
