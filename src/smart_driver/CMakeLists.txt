cmake_minimum_required(VERSION 3.8)
project(smart_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Dependencies ──────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ecam_mecanum_wheels_custom_messages REQUIRED)

# ── smart_driver library (define FIRST so executables can link to it) ─────────
add_library(smart_driver_lib
  src/smart_driver.cpp
)

target_include_directories(smart_driver_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(TARGETS smart_driver_lib
  EXPORT smart_driver_lib_export
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES include/smart_driver/smart_driver.hpp
  DESTINATION include/smart_driver
)


# ── motor_speed_publisher ─────────────────────────────────────────────────────
add_executable(motor_speed_publisher
  src/motor_speed_pub.cpp
)

target_include_directories(motor_speed_publisher PRIVATE
  include
)

target_link_libraries(motor_speed_publisher
  smart_driver_lib
)

ament_target_dependencies(motor_speed_publisher
  rclcpp
)

install(TARGETS motor_speed_publisher
  DESTINATION lib/${PROJECT_NAME}
)

# ── can_initializer_node ──────────────────────────────────────────────────────
add_executable(can_initializer
  src/can_initializer.cpp
)

target_include_directories(can_initializer PRIVATE
  include
)

ament_target_dependencies(can_initializer
  rclcpp
)

install(TARGETS can_initializer
  DESTINATION lib/${PROJECT_NAME}
)

# ── speed_feedback_publisher ──────────────────────────────────────────────────
add_executable(speed_feedback_publisher
  src/speed_feedback_publisher.cpp
)

target_include_directories(speed_feedback_publisher PRIVATE
  include
)

target_link_libraries(speed_feedback_publisher
  smart_driver_lib
)

ament_target_dependencies(speed_feedback_publisher
  rclcpp
  ecam_mecanum_wheels_custom_messages
)

install(TARGETS speed_feedback_publisher
  DESTINATION lib/${PROJECT_NAME}
)

# ── Testing ───────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_targets(smart_driver_lib_export HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_package()