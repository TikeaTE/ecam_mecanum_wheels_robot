#include <atomic>
#include <chrono>
#include <cstring>
#include <memory>
#include <thread>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "ecam_mecanum_wheels_custom_messages/msg/encoder_feedback.hpp"

using namespace std::chrono_literals;
using EncoderFeedback = ecam_mecanum_wheels_custom_messages::msg::EncoderFeedback;

class SpeedFeedbackPublisher final : public rclcpp::Node
{
public:
    SpeedFeedbackPublisher()
    : Node("speed_feedback_publisher"),
      sock_(-1),
      running_(true)
    {
        publisher_ = this->create_publisher<EncoderFeedback>("/encoder_feedback", 10);

        if (!setup_socket()) {
            RCLCPP_ERROR(get_logger(), "Failed to open CAN socket — is can_initializer running?");
            return;
        }

        receiver_thread_ = std::thread(&SpeedFeedbackPublisher::receive_loop, this);
        RCLCPP_INFO(get_logger(), "SpeedFeedbackPublisher started, publishing on /encoder_feedback");
    }

    ~SpeedFeedbackPublisher() override
    {
        running_.store(false);
        if (receiver_thread_.joinable()) receiver_thread_.join();
        if (sock_ >= 0) ::close(sock_);
    }

private:
    static float unpack_f32_le(const uint8_t * data)
    {
        float value;
        std::memcpy(&value, data, sizeof(float));
        return value;
    }

    bool setup_socket()
    {
        sock_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (sock_ < 0) return false;

        struct ifreq ifr {};
        std::strncpy(ifr.ifr_name, "can0", IFNAMSIZ - 1);

        if (::ioctl(sock_, SIOCGIFINDEX, &ifr) < 0) {
            ::close(sock_); sock_ = -1;
            return false;
        }

        const int if_index = ifr.ifr_ifindex;

        // Check interface is UP
        int tmp = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (tmp < 0 || ::ioctl(tmp, SIOCGIFFLAGS, &ifr) < 0 || !(ifr.ifr_flags & IFF_UP)) {
            if (tmp >= 0) ::close(tmp);
            ::close(sock_); sock_ = -1;
            return false;
        }
        ::close(tmp);

        struct sockaddr_can addr {};
        addr.can_family  = AF_CAN;
        addr.can_ifindex = if_index;

        if (::bind(sock_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
            ::close(sock_); sock_ = -1;
            return false;
        }

        return true;
    }

    void receive_loop()
    {
        while (running_.load()) {
            if (sock_ < 0) {
                std::this_thread::sleep_for(500ms);
                continue;
            }

            fd_set read_fds;
            FD_ZERO(&read_fds);
            FD_SET(sock_, &read_fds);

            struct timeval timeout {};
            timeout.tv_usec = 200000;  // 200 ms

            const int rc = ::select(sock_ + 1, &read_fds, nullptr, nullptr, &timeout);
            if (rc <= 0) continue;

            struct can_frame frame {};
            if (::read(sock_, &frame, sizeof(frame)) != static_cast<ssize_t>(sizeof(frame))) continue;
            if ((frame.can_id & CAN_ERR_FLAG) != 0U) continue;

            const uint32_t arb_id = frame.can_id & CAN_SFF_MASK;

            // Accept feedback IDs 101–104 (motor command ID + 100)
            if (arb_id < 101U || arb_id > 104U || frame.can_dlc < 8U) continue;

            EncoderFeedback msg;
            msg.can_id   = static_cast<uint16_t>(arb_id);
            msg.position = unpack_f32_le(frame.data + 0);
            msg.speed    = unpack_f32_le(frame.data + 4);
            publisher_->publish(msg);
        }
    }

    rclcpp::Publisher<EncoderFeedback>::SharedPtr publisher_;
    std::thread  receiver_thread_;
    std::atomic<bool> running_;
    int sock_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SpeedFeedbackPublisher>());
    rclcpp::shutdown();
    return 0;
}
