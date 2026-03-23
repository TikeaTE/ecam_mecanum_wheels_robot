cmake_minimum_required(VERSION 3.8)
project(ecam_mecanum_wheels_custom_messages)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CanMsg.msg"
  "msg/DigitalAndAnalogFeedback.msg"
  "msg/DigitalAndSolenoidCommand.msg"
  "msg/EncoderFeedback.msg"
  "msg/MotorCommand.msg"
  "msg/MotorArray.msg"
  "msg/PwmCommand.msg"
  "msg/RobomasterCommand.msg"
  "msg/RobomasterCurrentCommand.msg"
  "msg/RobomasterFeedback.msg"
  "msg/ServoCommand.msg"
  "msg/VescCommand.msg"
  "msg/VescFeedback.msg"
  "msg/YoloDetection.msg"
  "msg/YoloDetectionArray.msg"
  "msg/BRTFeedback.msg"
  "msg/DamiaoCommand.msg"
  "msg/SwerveCommand.msg"
  "msg/SwerveFeedback.msg"
  "msg/VescStatusOne.msg"
  "msg/VescStatusTwo.msg"
  "msg/VescStatusThree.msg"
  "msg/VescStatusFour.msg"
  "srv/ResetOdom.srv"
  "msg/MotorSpeedCommand.msg"
)

ament_package()


