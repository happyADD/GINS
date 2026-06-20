#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"
#include <cmath>

inline void PositionUpdate(Second dt, NavigationState& nav) {
    double lat_rad = nav.latitude * constants::kDegToRad;
    double Rm = EarthMeridianRadius(lat_rad);
    double Rn = EarthPrimeVerticalRadius(lat_rad);
    double Ve = nav.velo_ned(0), Vn = nav.velo_ned(1), Vu = nav.velo_ned(2);
    double h = nav.altitude;

    h += dt * Vu;
    double lat_new = lat_rad + dt * Vn / (Rm + h);
    double lon_new = nav.longitude * constants::kDegToRad + dt * Ve / ((Rn + h) * std::cos(lat_rad));

    nav.altitude  = h;
    nav.latitude  = lat_new * constants::kRadToDeg;
    nav.longitude = lon_new * constants::kRadToDeg;
}
