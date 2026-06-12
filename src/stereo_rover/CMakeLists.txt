cmake_minimum_required(VERSION 3.8)
project(stereo_rover)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# ── Installer tous les dossiers du package ────────────────────────────
install(
  DIRECTORY
    urdf
    config
    launch
    worlds
    rviz
    maps
    docs
  DESTINATION share/${PROJECT_NAME}/
)

# ── Scripts Python exécutables ────────────────────────────────────────
install(
  PROGRAMS
    scripts/stereo_to_scan_node.py
    scripts/object_tracker_node.py
    scripts/realtime_graphs_node.py
    scripts/plot_graphs.py
    scripts/line_follower_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
