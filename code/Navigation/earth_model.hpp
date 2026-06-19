#pragma once
#include "types.hpp"
#include <cmath>

inline double EarthMeridianRadius(double lat_rad) noexcept {
    double sl = std::sin(lat_rad);
    return constants::kRe * (1.0 - 2.0 * constants::kF + 3.0 * constants::kF * sl * sl);
}

inline double EarthPrimeVerticalRadius(double lat_rad) noexcept {
    double sl = std::sin(lat_rad);
    return constants::kRe * (1.0 + constants::kF * sl * sl);
}

inline Vector3d EarthRateN(double lat_rad) noexcept {
    return {0.0, constants::kWie * std::cos(lat_rad), constants::kWie * std::sin(lat_rad)};
}

inline Vector3d TransportRateN(double vn, double ve, double lat_rad, double alt_m) noexcept {
    double Rm = EarthMeridianRadius(lat_rad);
    double Rn = EarthPrimeVerticalRadius(lat_rad);
    return {-vn / (Rm + alt_m), ve / (Rn + alt_m), ve / (Rn + alt_m) * std::tan(lat_rad)};
}

inline double NormalGravity(double lat_rad) noexcept {
    double sl = std::sin(lat_rad);
    return constants::kGravity0 * (1.0 + 0.0053024 * sl * sl - 0.00000582 * sl * sl * sl * sl);
}
