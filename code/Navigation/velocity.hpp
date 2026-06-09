#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"
#include <cmath>

namespace gnss_ins::sins::velocity {

inline void Update(Second dt, const Vector3d& accel_mpss, NavigationState& nav) {
    double lat_rad = nav.latitude * constants::kDegToRad;
    double h = nav.altitude;

    // 比力投影 F^n = C_b^n * F^b
    Matrix3d Cnb = transform::EulerToDcmNb(nav.roll, nav.pitch, nav.yaw);
    Vector3d Fn = Cnb.transpose() * accel_mpss;

    Vector3d Wien = earth::EarthRateN(lat_rad);
    Vector3d Wenn = earth::TransportRateN(nav.velo_ned(1), nav.velo_ned(0), lat_rad, h);
    Vector3d W_in_en = 2.0 * Wien + Wenn;

    // 哥氏力补偿
    Vector3d coriolis = W_in_en.cross(nav.velo_ned);

    // 重力
    Vector3d gravity(0.0, 0.0, -constants::kGravity0);

    // 一阶欧拉积分
    nav.velo_ned += dt * (Fn - coriolis + gravity);
}

} // namespace gnss_ins::sins::velocity
