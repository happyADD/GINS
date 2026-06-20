#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"
#include <cmath>

inline void VelocityUpdate(Second dt, const Vector3d& accel_mpss, NavigationState& nav) {
    double lat_rad = nav.latitude * constants::kDegToRad;
    Matrix3d Cnb = EulerToDcmNb(nav.roll, nav.pitch, nav.yaw);
    Vector3d Fn = Cnb.transpose() * accel_mpss;

    Vector3d Wien = EarthRateN(lat_rad);
    Vector3d Wenn = TransportRateN(nav.velo_ned(1), nav.velo_ned(0), lat_rad, nav.altitude);
    Vector3d W_in_en = 2.0 * Wien + Wenn;
    Vector3d coriolis = W_in_en.cross(nav.velo_ned);
    Vector3d gravity(0.0, 0.0, -NormalGravity(lat_rad));

    nav.velo_ned += dt * (Fn - coriolis + gravity);
}
