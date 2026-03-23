#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mecanum_kinematic/mecanum_kinematic.hpp"
#include "smart_driver/smart_driver.hpp"

using namespace std::chrono_literals;

// ── Robot physical parameters ─────────────────────────────────────────────────
static constexpr float WHEEL_RADIUS = 0.04f;   // meters 
static constexpr float HALF_WHEELBASE  = 0.12f;   // lx: front-back / 2 (m)
static constexpr float HALF_TRACKWIDTH = 0.15f;   // ly: left-right / 2 (m)

// ── CAN IDs ───────────────────────────────────────────────────────────────────
static constexpr uint8_t CAN_ID_FL = 1U;
static constexpr uint8_t CAN_ID_FR = 2U;
static constexpr uint8_t CAN_ID_BR = 3U;
static constexpr uint8_t CAN_ID_BL = 4U;

class MecanumDriveNode final : public rclcpp::Node
{
public:
  MecanumDriveNode()
  : Node("mecanum_drive_node"),
    kinematic_(WHEEL_RADIUS, HALF_WHEELBASE, HALF_TRACKWIDTH),
    fl_("can0", CAN_ID_FL),
    fr_("can0", CAN_ID_FR),
    br_("can0", CAN_ID_BR),
    bl_("can0", CAN_ID_BL)
  {
    if (!fl_.join_can() || !fr_.join_can() || !br_.join_can() || !bl_.join_can()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to join CAN — is can_initializer running?");
    }

    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&MecanumDriveNode::cmd_vel_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "MecanumDriveNode started, listening on /cmd_vel");
  }

private:
  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    const float vx    = static_cast<float>(msg->linear.x);
    const float vy    = static_cast<float>(msg->linear.y);
    const float omega = static_cast<float>(msg->angular.z);

    float rpm_fl = 0.0f, rpm_fr = 0.0f, rpm_bl = 0.0f, rpm_br = 0.0f;

    kinematic_.inverse_kinematic(vx, vy, omega, rpm_fl, rpm_fr, rpm_bl, rpm_br);

    RCLCPP_DEBUG(this->get_logger(),
      "FL=%.2f FR=%.2f BL=%.2f BR=%.2f (RPM)",
      rpm_fl, rpm_fr, rpm_bl, rpm_br);

    // SmartDriver::set_speed expects rad/s — convert back from RPM
    const float rpm_to_rads = static_cast<float>(M_PI) / 30.0f;

    fl_.set_speed(rpm_fl * rpm_to_rads);
    fr_.set_speed(rpm_fr * rpm_to_rads);
    bl_.set_speed(rpm_bl * rpm_to_rads);
    br_.set_speed(rpm_br * rpm_to_rads);
  }

  MecanumKinematic kinematic_;

  SmartDriver fl_;
  SmartDriver fr_;
  SmartDriver br_;
  SmartDriver bl_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MecanumDriveNode>());
  rclcpp::shutdown();
  return 0;
}