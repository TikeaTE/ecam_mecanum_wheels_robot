#include <chrono>
#include <memory>
#include <array>

#include "rclcpp/rclcpp.hpp"
#include "smart_driver/smart_driver.hpp"

using namespace std::chrono_literals;

class MotorSpeedPublisher final : public rclcpp::Node
{
public:
  MotorSpeedPublisher()
  : Node("motor_speed_publisher"),
    motor1_("can0", 1),
    motor2_("can0", 2),
    motor3_("can0", 3),
    motor4_("can0", 4)
  {
    motor1_.join_can();
    motor2_.join_can();
    motor3_.join_can();
    motor4_.join_can();

    timer_ = this->create_wall_timer(
      100ms, std::bind(&MotorSpeedPublisher::timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "MotorSpeedPublisher started. Publishing at 10 Hz.... hahaha");
  }

private:
  void timer_callback()
  {
    RCLCPP_INFO(this->get_logger(), "timer fired");
    motor1_.set_speed(10.0f);
    motor2_.set_speed(10.0f);
    motor3_.set_speed(10.0f);
    motor4_.set_speed(10.0f);
  }

  SmartDriver motor1_;
  SmartDriver motor2_;
  SmartDriver motor3_;
  SmartDriver motor4_;

  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotorSpeedPublisher>());
  rclcpp::shutdown();
  return 0;
}