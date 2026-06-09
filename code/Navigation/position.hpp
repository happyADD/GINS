#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include <cmath>

namespace gnss_ins::sins::position {

inline void Update(Second dt, NavigationState& nav) {
    double lat_rad = nav.latitude * constants::kDegToRad;
    double Rm = earth::MeridianRadius(lat_rad);
    double Rn = earth::PrimeVerticalRadius(lat_rad);
    double h = nav.altitude;

    double Ve = nav.velo_ned(0);
    double Vn = nav.velo_ned(1);
    double Vu = nav.velo_ned(2);

    h += dt * Vu;
    double lat_new = lat_rad + dt * Vn / (Rm + h);
    double lon_new = nav.longitude * constants::kDegToRad + dt * Ve / ((Rn + h) * std::cos(lat_rad));

    nav.altitude  = h;
    nav.latitude  = lat_new * constants::kRadToDeg;
    nav.longitude = lon_new * constants::kRadToDeg;
}

} // namespace gnss_ins::sins::position
