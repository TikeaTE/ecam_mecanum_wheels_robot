#include <atomic>
#include <map>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "mecanum_kinematic/mecanum_kinematic.hpp"
#include "smart_driver/smart_driver.hpp"

using namespace std::chrono_literals;

// ── Robot physical parameters (match mecanum_drive_node) ──────────────────────
static constexpr float WHEEL_RADIUS      = 0.04f;
static constexpr float HALF_WHEELBASE    = 0.12f;
static constexpr float HALF_TRACKWIDTH   = 0.15f;
static constexpr float CHASSIS_HEIGHT    = 0.03f;
static constexpr float RPM_TO_RADS       = static_cast<float>(M_PI) / 30.0f;

// ── Feedback CAN IDs ───────────────────────────────────────────────────────────
static constexpr uint32_t FB_FL = 101U;
static constexpr uint32_t FB_FR = 102U;
static constexpr uint32_t FB_BR = 103U;
static constexpr uint32_t FB_BL = 104U;

class MecanumDriveAndOdom final : public rclcpp::Node
{
public:
    MecanumDriveAndOdom()
    : Node("mecanum_drive_and_odom"),
      kinematic_(WHEEL_RADIUS, HALF_WHEELBASE, HALF_TRACKWIDTH),
      fl_("can0", 1), fr_("can0", 2), br_("can0", 3), bl_("can0", 4),
      recv_sock_(-1),
      running_(true),
      x_(0.0f), y_(0.0f), theta_(0.0f),
      w_fl_(0.0f), w_fr_(0.0f), w_br_(0.0f), w_bl_(0.0f),
      last_time_(this->now())
    {
        // ── Drive (always required) ───────────────────────────────────────────
        if (!fl_.join_can() || !fr_.join_can() || !br_.join_can() || !bl_.join_can()) {
            RCLCPP_ERROR(get_logger(), "Failed to join CAN — is can_initializer running?");
            return;
        }

        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            std::bind(&MecanumDriveAndOdom::cmd_vel_callback, this, std::placeholders::_1));

        RCLCPP_INFO(get_logger(), "Drive ready — listening on /cmd_vel");

        // ── Odometry (optional — runs only if recv socket opens) ─────────────
        if (!setup_recv_socket()) {
            RCLCPP_WARN(get_logger(), "Failed to open recv socket — odometry disabled");
            return;
        }

        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom/wheel", 10);

        odom_timer_ = this->create_wall_timer(
            20ms, std::bind(&MecanumDriveAndOdom::publish_odometry, this));

        receiver_thread_ = std::thread(&MecanumDriveAndOdom::receive_loop, this);

        RCLCPP_INFO(get_logger(), "Odometry ready — publishing on /odom/wheel");
    }

    ~MecanumDriveAndOdom() override
    {
        running_.store(false);
        if (receiver_thread_.joinable()) receiver_thread_.join();
        if (recv_sock_ >= 0) ::close(recv_sock_);
    }

private:
    /* ── Forward kinematics (derived from inverse) ─────────────────────────────
     *   w_fl =  (vx - vy - k*omega) / r      ──► invert:
     *   vx    = r/4        * ( w_fl + w_fr + w_bl + w_br)
     *   vy    = r/4        * (-w_fl + w_fr + w_bl - w_br)
     *   omega = r/(4*(lx+ly)) * (-w_fl + w_fr - w_bl + w_br)
     * ────────────────────────────────────────────────────────────────────────── */
    static void forward_kinematic(
        float w_fl, float w_fr, float w_bl, float w_br,
        float& vx, float& vy, float& omega)
    {
        const float k = HALF_WHEELBASE + HALF_TRACKWIDTH;
        vx    = (WHEEL_RADIUS / 4.0f) * ( w_fl + w_fr + w_bl + w_br);
        vy    = (WHEEL_RADIUS / 4.0f) * (-w_fl + w_fr + w_bl - w_br);
        omega = (WHEEL_RADIUS / (4.0f * k)) * (-w_fl + w_fr - w_bl + w_br);
    }

    /* ── CAN receive socket ─────────────────────────────────────────────────── */
    bool setup_recv_socket()
    {
        recv_sock_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (recv_sock_ < 0) return false;

        struct ifreq ifr {};
        std::strncpy(ifr.ifr_name, "can0", IFNAMSIZ - 1);

        if (::ioctl(recv_sock_, SIOCGIFINDEX, &ifr) < 0) {
            ::close(recv_sock_); recv_sock_ = -1;
            return false;
        }
        const int if_index = ifr.ifr_ifindex;

        struct sockaddr_can addr {};
        addr.can_family  = AF_CAN;
        addr.can_ifindex = if_index;

        if (::bind(recv_sock_,
                   reinterpret_cast<struct sockaddr *>(&addr),
                   sizeof(addr)) < 0) {
            ::close(recv_sock_); recv_sock_ = -1;
            return false;
        }
        return true;
    }

    /* ── Receiver thread ────────────────────────────────────────────────────── */
    void receive_loop()
    {
        while (running_.load()) {
            fd_set fds;
            FD_ZERO(&fds);
            FD_SET(recv_sock_, &fds);
            struct timeval tv { 0, 200000 };   // 200 ms timeout

            if (::select(recv_sock_ + 1, &fds, nullptr, nullptr, &tv) <= 0) continue;

            struct can_frame frame {};
            if (::read(recv_sock_, &frame, sizeof(frame)) !=
                static_cast<ssize_t>(sizeof(frame))) continue;

            if ((frame.can_id & CAN_ERR_FLAG) != 0U) continue;
            if (frame.can_dlc < 8U) continue;

            const uint32_t id = frame.can_id & CAN_SFF_MASK;
            float speed = 0.0f;
            std::memcpy(&speed, frame.data + 4, sizeof(float));

            std::lock_guard<std::mutex> lock(speed_mutex_);
            if      (id == FB_FL) w_fl_ = speed;
            else if (id == FB_FR) w_fr_ = speed;
            else if (id == FB_BR) w_br_ = speed;
            else if (id == FB_BL) w_bl_ = speed;
        }
    }

    /* ── cmd_vel → motor commands ───────────────────────────────────────────── */
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        const float vx    = static_cast<float>(msg->linear.x);
        const float vy    = static_cast<float>(msg->linear.y);
        const float omega = static_cast<float>(msg->angular.z);

        float rpm_fl = 0.0f, rpm_fr = 0.0f, rpm_bl = 0.0f, rpm_br = 0.0f;
        kinematic_.inverse_kinematic(vx, vy, omega, rpm_fl, rpm_fr, rpm_bl, rpm_br);

        fl_.set_speed(rpm_fl * RPM_TO_RADS);
        fr_.set_speed(rpm_fr * RPM_TO_RADS);
        br_.set_speed(rpm_br * RPM_TO_RADS);
        bl_.set_speed(rpm_bl * RPM_TO_RADS);
    }

    /* ── Odometry + TF ──────────────────────────────────────────────────────── */
    void publish_odometry()
    {
        float w_fl, w_fr, w_br, w_bl;
        {
            std::lock_guard<std::mutex> lock(speed_mutex_);
            w_fl = w_fl_; w_fr = w_fr_; w_br = w_br_; w_bl = w_bl_;
        }

        float vx = 0.0f, vy = 0.0f, omega = 0.0f;
        forward_kinematic(w_fl, w_fr, w_bl, w_br, vx, vy, omega);

        const rclcpp::Time now = this->now();
        const double dt = (now - last_time_).seconds();
        last_time_ = now;

        x_     += (vx * std::cos(theta_) - vy * std::sin(theta_)) * dt;
        y_     += (vx * std::sin(theta_) + vy * std::cos(theta_)) * dt;
        theta_ += omega * dt;

        // ── Odometry message ─────────────────────────────────────────────────
        nav_msgs::msg::Odometry odom;
        odom.header.stamp    = now;
        odom.header.frame_id = "odom";
        odom.child_frame_id  = "base_footprint";

        odom.pose.pose.position.x    = x_;
        odom.pose.pose.position.y    = y_;
        odom.pose.pose.orientation.z = std::sin(theta_ * 0.5f);
        odom.pose.pose.orientation.w = std::cos(theta_ * 0.5f);

        odom.twist.twist.linear.x  = vx;
        odom.twist.twist.linear.y  = vy;
        odom.twist.twist.angular.z = omega;

        odom.pose.covariance  = {1e6, 0, 0, 0, 0, 0,
                                 0, 1e6, 0, 0, 0, 0,
                                 0, 0, 1e6, 0, 0, 0,
                                 0, 0, 0, 1e6, 0, 0,
                                 0, 0, 0, 0, 1e6, 0,
                                 0, 0, 0, 0, 0, 1e6};
        odom.twist.covariance = {0.1, 0, 0, 0, 0, 0,
                                 0, 0.1, 0, 0, 0, 0,
                                 0, 0, 1e6, 0, 0, 0,
                                 0, 0, 0, 1e6, 0, 0,
                                 0, 0, 0, 0, 1e6, 0,
                                 0, 0, 0, 0, 0, 1.0};
        odom_pub_->publish(odom);

        // ── TF: odom → base_footprint ────────────────────────────────────────
        geometry_msgs::msg::TransformStamped odom_tf;
        odom_tf.header.stamp            = now;
        odom_tf.header.frame_id         = "odom";
        odom_tf.child_frame_id          = "base_footprint";
        odom_tf.transform.translation.x = x_;
        odom_tf.transform.translation.y = y_;
        odom_tf.transform.translation.z = 0.0;
        odom_tf.transform.rotation.z    = std::sin(theta_ * 0.5f);
        odom_tf.transform.rotation.w    = std::cos(theta_ * 0.5f);
        tf_broadcaster_->sendTransform(odom_tf);

        // ── TF: base_link → wheel links ──────────────────────────────────────
        publish_wheel_tf(now, "fl_wheel", HALF_WHEELBASE,  HALF_TRACKWIDTH, w_fl, dt);
        publish_wheel_tf(now, "fr_wheel", HALF_WHEELBASE, -HALF_TRACKWIDTH, w_fr, dt);
        publish_wheel_tf(now, "bl_wheel",-HALF_WHEELBASE,  HALF_TRACKWIDTH, w_bl, dt);
        publish_wheel_tf(now, "br_wheel",-HALF_WHEELBASE, -HALF_TRACKWIDTH, w_br, dt);
    }

    void publish_wheel_tf(const rclcpp::Time& now,
                          const std::string& name,
                          float tx, float ty,
                          float wheel_rad_s, double dt)
    {
        wheel_angles_[name] += wheel_rad_s * static_cast<float>(dt);
        const float half_angle = wheel_angles_[name] * 0.5f;

        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp            = now;
        tf.header.frame_id         = "base_link";
        tf.child_frame_id          = name;
        tf.transform.translation.x = tx;
        tf.transform.translation.y = ty;
        tf.transform.translation.z = -CHASSIS_HEIGHT / 2.0f;  // wheel z offset from base_link
        tf.transform.rotation.x    = 0.0;
        tf.transform.rotation.y    = std::sin(half_angle);
        tf.transform.rotation.z    = 0.0;
        tf.transform.rotation.w    = std::cos(half_angle);
        tf_broadcaster_->sendTransform(tf);
    }

    /* ── Members ────────────────────────────────────────────────────────────── */
    MecanumKinematic kinematic_;
    SmartDriver fl_, fr_, br_, bl_;

    int               recv_sock_;
    std::thread       receiver_thread_;
    std::atomic<bool> running_;
    std::mutex        speed_mutex_;

    float x_, y_, theta_;
    float w_fl_, w_fr_, w_br_, w_bl_;   // rad/s, updated by receiver thread
    rclcpp::Time last_time_;

    std::map<std::string, float> wheel_angles_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr      odom_pub_;
    rclcpp::TimerBase::SharedPtr                               odom_timer_;
    std::shared_ptr<tf2_ros::TransformBroadcaster>             tf_broadcaster_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MecanumDriveAndOdom>());
    rclcpp::shutdown();
    return 0;
}
