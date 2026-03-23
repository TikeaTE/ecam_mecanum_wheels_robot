#ifndef MECANUM_KINEMATIC_HPP
#define MECANUM_KINEMATIC_HPP

class MecanumKinematic {
public:
    // r  = wheel radius (m)
    // lx = half of wheelbase (front-back distance / 2) (m)
    // ly = half of track width (left-right distance / 2) (m)
    explicit MecanumKinematic(float r, float lx, float ly);

    // Inverse kinematic: cmd_vel -> wheel speeds in RPM
    // vx    = forward velocity (m/s)
    // vy    = lateral velocity (m/s)  +vy = strafe left
    // omega = angular velocity (rad/s) +omega = turn left
    void inverse_kinematic(
        float vx, float vy, float omega,
        float& rpm_fl, float& rpm_fr,
        float& rpm_bl, float& rpm_br) const;

private:
    float r_;   // wheel radius
    float lx_;  // half wheelbase
    float ly_;  // half track width

    static float rad_to_rpm(float rad_s);
};

#endif // MECANUM_KINEMATIC_HPP