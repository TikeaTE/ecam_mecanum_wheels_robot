#include "mecanum_kinematic/mecanum_kinematic.hpp"
#include <cmath>

/* =====================================================
 * Constructor
 * ===================================================== */
MecanumKinematic::MecanumKinematic(float r, float lx, float ly)
: r_(r), lx_(lx), ly_(ly)
{
}

/* =====================================================
 * rad/s -> RPM
 * ===================================================== */
float MecanumKinematic::rad_to_rpm(float rad_s)
{
    return rad_s * (30.0f / static_cast<float>(M_PI));
}

/* =====================================================
 * Inverse kinematic — mecanum X config
 *
 * Wheel layout:
 *   FL(1) --- FR(2)
 *    |           |
 *   BL(4) --- BR(3)
 *
 * X config roller equations:
 *   w_fl =  (vx - vy - (lx+ly)*omega) / r
 *   w_fr =  (vx + vy + (lx+ly)*omega) / r
 *   w_bl =  (vx + vy - (lx+ly)*omega) / r
 *   w_br =  (vx - vy + (lx+ly)*omega) / r
 * ===================================================== */
void MecanumKinematic::inverse_kinematic(
    float vx, float vy, float omega,
    float& rpm_fl, float& rpm_fr,
    float& rpm_bl, float& rpm_br) const
{
    const float k = lx_ + ly_;

    const float w_fl = (vx - vy - k * omega) / r_;
    const float w_fr = (vx + vy + k * omega) / r_;
    const float w_bl = (vx + vy - k * omega) / r_;
    const float w_br = (vx - vy + k * omega) / r_;

    rpm_fl = rad_to_rpm(w_fl);
    rpm_fr = rad_to_rpm(w_fr);
    rpm_bl = rad_to_rpm(w_bl);
    rpm_br = rad_to_rpm(w_br);
}