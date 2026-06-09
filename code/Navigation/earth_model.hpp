#pragma once
#include "types.hpp"
#include <cmath>

namespace gnss_ins::earth {

inline double MeridianRadius(double lat_rad) noexcept {
    double sl = std::sin(lat_rad);
    return constants::kRe * (1.0 - 2.0 * constants::kF + 3.0 * constants::kF * sl * sl);
}

inline double PrimeVerticalRadius(double lat_rad) noexcept {
    double sl = std::sin(lat_rad);
    return constants::kRe * (1.0 + constants::kF * sl * sl);
}

inline Vector3d EarthRateN(double lat_rad) noexcept {
    return {0.0, constants::kWie * std::cos(lat_rad), constants::kWie * std::sin(lat_rad)};
}

inline Vector3d TransportRateN(double vn, double ve, double lat_rad, double alt_m) noexcept {
    double h = alt_m;
    double Rm = MeridianRadius(lat_rad);
    double Rn = PrimeVerticalRadius(lat_rad);
    return {-vn / (Rm + h), ve / (Rn + h), ve / (Rn + h) * std::tan(lat_rad)};
}

inline double NormalGravity(double lat_rad, double alt_m) noexcept {
    (void)alt_m;
    double sl = std::sin(lat_rad);
    return constants::kGravity0 * (1.0 + 0.0053024 * sl * sl - 0.00000582 * sl * sl * sl * sl);
}

} // namespace gnss_ins::earth
