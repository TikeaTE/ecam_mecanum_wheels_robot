#include "smart_driver/smart_driver.hpp"
#include <cstring>
#include <cstdio>
#include <cerrno>
#include <iostream>
#include <sys/select.h>

/* =====================================================
 * Constructor / Destructor
 * ===================================================== */
SmartDriver::SmartDriver(const std::string& can_interface, uint8_t can_id)
: iface_(can_interface), can_id_(can_id), sock_(-1)
{
}

SmartDriver::~SmartDriver()
{
    close();
}

/* =====================================================
 * join_can — attach to an existing CAN interface
 * Requires can_initializer to have brought the bus up.
 * Call once before set_speed / stop.
 * ===================================================== */
bool SmartDriver::join_can()
{
    if (sock_ >= 0) return true;

    sock_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock_ < 0) {
        std::cerr << "[SmartDriver] fail to join can\n";
        return false;
    }

    struct ifreq ifr {};
    std::strncpy(ifr.ifr_name, iface_.c_str(), IFNAMSIZ - 1);

    if (::ioctl(sock_, SIOCGIFINDEX, &ifr) < 0) {
        ::close(sock_); sock_ = -1;
        std::cerr << "[SmartDriver] fail to join can\n";
        return false;
    }

    const int if_index = ifr.ifr_ifindex;  // save before SIOCGIFFLAGS overwrites the union

    {
        int tmp = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (tmp < 0 || ::ioctl(tmp, SIOCGIFFLAGS, &ifr) < 0 || !(ifr.ifr_flags & IFF_UP)) {
            if (tmp >= 0) ::close(tmp);
            ::close(sock_); sock_ = -1;
            std::cerr << "[SmartDriver] fail to join can — interface is down, run can_initializer first\n";
            return false;
        }
        ::close(tmp);
    }

    struct sockaddr_can addr {};
    addr.can_family  = AF_CAN;
    addr.can_ifindex = if_index;

    if (::bind(sock_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(sock_); sock_ = -1;
        std::cerr << "[SmartDriver] fail to join can\n";
        return false;
    }

    std::cerr << "[SmartDriver] joined can successfully\n";
    return true;
}

/* =====================================================
 * Close — release the socket
 * ===================================================== */
void SmartDriver::close()
{
    if (sock_ >= 0) {
        ::close(sock_);
        sock_ = -1;
    }
}

/* =====================================================
 * Pack float32 little-endian into 4 bytes
 * ===================================================== */
void SmartDriver::pack_f32_le(uint8_t* dst, float value)
{
    uint32_t raw = 0U;
    std::memcpy(&raw, &value, sizeof(raw));
    dst[0] = static_cast<uint8_t>(raw          & 0xFFU);
    dst[1] = static_cast<uint8_t>((raw >> 8U)  & 0xFFU);
    dst[2] = static_cast<uint8_t>((raw >> 16U) & 0xFFU);
    dst[3] = static_cast<uint8_t>((raw >> 24U) & 0xFFU);
}

/* =====================================================
 * Build and send CAN frame
 *
 * CAN frame layout (8 bytes, standard frame):
 *   Byte 0   : control flags (0x02 = speedmode)
 *   Byte 1   : 0x00 (unused)
 *   Bytes 2-5: goal as float32 little-endian (rad/s)
 *   Bytes 6-7: 0x00 (unused)
 * ===================================================== */
bool SmartDriver::send_can_frame(uint8_t byte0, float goal)
{
    if (sock_ < 0) {
        std::cerr << "[SmartDriver] Socket not open, call join_can() first\n";
        return false;
    }

    struct can_frame frame {};
    frame.can_id  = can_id_ & CAN_SFF_MASK;
    frame.can_dlc = 8U;

    frame.data[0] = byte0;
    frame.data[1] = 0x00U;
    pack_f32_le(frame.data + 2, goal);
    frame.data[6] = 0x00U;
    frame.data[7] = 0x00U;

    const ssize_t written = ::write(sock_, &frame, sizeof(frame));
    if (written != static_cast<ssize_t>(sizeof(frame))) {
        if (errno != ENOBUFS) perror("SmartDriver: write");
        return false;
    }

    return true;
}

/* =====================================================
 * Set speed in rad/s — always speed mode (bit1 = 1)
 * ===================================================== */
bool SmartDriver::set_speed(float speed_rad_s)
{
    return send_can_frame(0x02U, speed_rad_s);
}

/* =====================================================
 * Stop — speed mode with goal = 0.0
 * ===================================================== */
bool SmartDriver::stop()
{
    return send_can_frame(0x02U, 0.0f);
}

/* =====================================================
 * Read speed feedback (non-blocking)
 * Feedback frame CAN ID = command CAN ID + 100
 * Frame layout (8 bytes, float32 LE):
 *   Bytes 0-3 : position (rad)
 *   Bytes 4-7 : speed    (rad/s)
 * ===================================================== */
bool SmartDriver::read_speed(float& speed_rad_s)
{
    if (sock_ < 0) return false;

    // Non-blocking check with select
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(sock_, &fds);
    struct timeval tv { 0, 0 };
    if (::select(sock_ + 1, &fds, nullptr, nullptr, &tv) <= 0) return false;

    struct can_frame frame {};
    if (::read(sock_, &frame, sizeof(frame)) != static_cast<ssize_t>(sizeof(frame))) return false;

    // Accept only the feedback ID for this motor (command ID + 100)
    if ((frame.can_id & CAN_SFF_MASK) != static_cast<canid_t>(can_id_ + 100U)) return false;
    if (frame.can_dlc < 8U) return false;

    std::memcpy(&speed_rad_s, frame.data + 4, sizeof(float));
    return true;
}