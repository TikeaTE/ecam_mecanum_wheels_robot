#include <rclcpp/rclcpp.hpp>

#include <net/if.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <unistd.h>

#include <string>
#include <stdexcept>
#include <memory>

class CANInitializerNode : public rclcpp::Node
{
public:
    CANInitializerNode()
    : Node("can_initializer_node"), socket_fd_(-1)
    {
        this->declare_parameter<std::string>("interface", "can0");
        this->declare_parameter<int>("bitrate", 1000000);

        interface_ = this->get_parameter("interface").as_string();
        bitrate_   = this->get_parameter("bitrate").as_int();

        setup_can();

        RCLCPP_INFO(this->get_logger(), "CAN bus ready on %s (fd=%d)", interface_.c_str(), socket_fd_);
        RCLCPP_INFO(this->get_logger(), "Run your other nodes now - they can use CAN without initialization");
    }

    ~CANInitializerNode() override
    {
        if (socket_fd_ >= 0) {
            ::close(socket_fd_);
        }
        std::system(("sudo ip link set " + interface_ + " down").c_str());
        RCLCPP_INFO(this->get_logger(), "CAN interface %s shut down", interface_.c_str());
    }

private:
    std::string interface_;
    int         bitrate_;
    int         socket_fd_;

    void setup_can()
    {
        // Bring interface down first (ignore errors)
        std::system(("sudo ip link set " + interface_ + " down").c_str());

        // Bring interface up with the requested bitrate
        std::string up_cmd =
            "sudo ip link set " + interface_ + " up type can bitrate " + std::to_string(bitrate_);

        if (std::system(up_cmd.c_str()) != 0) {
            throw std::runtime_error("Failed to bring up CAN interface: " + interface_);
        }

        // Increase TX queue length (default 10 is too small — causes ENOBUFS)
        std::system(("sudo ip link set " + interface_ + " txqueuelen 1000").c_str());

        // Let the interface stabilise
        usleep(500000);  // 500 ms

        // Verify interface is UP
        std::string check_cmd =
            "ip link show " + interface_ + " 2>&1 | grep -q 'state UP'";
        if (std::system(check_cmd.c_str()) != 0) {
            throw std::runtime_error("CAN interface " + interface_ + " failed to come up");
        }

        // Open raw SocketCAN socket
        socket_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (socket_fd_ < 0) {
            throw std::runtime_error("Failed to open CAN socket");
        }

        // Resolve interface index
        struct ifreq ifr {};
        std::strncpy(ifr.ifr_name, interface_.c_str(), IFNAMSIZ - 1);
        if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
            ::close(socket_fd_);
            socket_fd_ = -1;
            throw std::runtime_error("ioctl SIOCGIFINDEX failed for " + interface_);
        }

        // Bind socket to interface
        struct sockaddr_can addr {};
        addr.can_family  = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (bind(socket_fd_,
                 reinterpret_cast<struct sockaddr *>(&addr),
                 sizeof(addr)) < 0)
        {
            ::close(socket_fd_);
            socket_fd_ = -1;
            throw std::runtime_error("Failed to bind CAN socket on " + interface_);
        }
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    try {
        auto node = std::make_shared<CANInitializerNode>();
        rclcpp::spin(node);
    } catch (const std::exception & e) {
        RCLCPP_FATAL(rclcpp::get_logger("main"), "Fatal error: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}