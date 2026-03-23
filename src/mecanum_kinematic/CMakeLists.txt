cmake_minimum_required(VERSION 3.8)
project(mecanum_kinematic)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Dependencies ─────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(smart_driver REQUIRED)

# ── mecanum_kinematic library ─────────────────────────────────────────────────
add_library(mecanum_kinematic_lib
  src/mecanum_kinematic.cpp
)

target_include_directories(mecanum_kinematic_lib PUBLIC
  include
)

install(TARGETS mecanum_kinematic_lib
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES include/mecanum_kinematic/mecanum_kinematic.hpp
  DESTINATION include/mecanum_kinematic
)

# ── mecanum_drive_node ────────────────────────────────────────────────────────
add_executable(mecanum_drive_node
  src/mecanum_drive_node.cpp
)

target_include_directories(mecanum_drive_node PRIVATE
  include
)

target_link_libraries(mecanum_drive_node
  mecanum_kinematic_lib
  smart_driver::smart_driver_lib
)

ament_target_dependencies(mecanum_drive_node
  rclcpp
  geometry_msgs
)

install(TARGETS mecanum_drive_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}/
)

# ── mecanum_drive_and_odom ────────────────────────────────────────────────────
add_executable(mecanum_drive_and_odom
  src/mecanum_drive_and_odom.cpp
)

target_include_directories(mecanum_drive_and_odom PRIVATE
  include
)

target_link_libraries(mecanum_drive_and_odom
  mecanum_kinematic_lib
  smart_driver::smart_driver_lib
)

ament_target_dependencies(mecanum_drive_and_odom
  rclcpp
  geometry_msgs
  nav_msgs
  tf2_ros
)

install(TARGETS mecanum_drive_and_odom
  DESTINATION lib/${PROJECT_NAME}
)

# ── Testing ───────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()