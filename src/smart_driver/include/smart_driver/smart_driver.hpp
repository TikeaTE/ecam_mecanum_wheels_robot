#ifndef SMART_DRIVER_HPP
#define SMART_DRIVER_HPP

#include <cstdint>
#include <cstring>
#include <string>

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

class SmartDriver {
public:
    explicit SmartDriver(const std::string& can_interface, uint8_t can_id);
    ~SmartDriver();

    // Call this once before using the driver (requires can_initializer to be running)
    bool join_can();
    void close();

    // Set speed in rad/s (speedmode always enabled)
    bool set_speed(float speed_rad_s);

    // Stop the motor (speed = 0)
    bool stop();

    // Read speed feedback from the motor (non-blocking).
    // Returns true and fills speed_rad_s if a feedback frame is available.
    // Feedback CAN ID = command CAN ID + 100.
    bool read_speed(float& speed_rad_s);

private:
    std::string iface_;
    uint8_t     can_id_;
    int         sock_;

    bool send_can_frame(uint8_t byte0, float goal);
    static void pack_f32_le(uint8_t* dst, float value);
};

#endif // SMART_DRIVER_HPP