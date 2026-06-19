#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include <cmath>

// FLU → RFU: X(R)=左(Y_FLU), Y(F)=前(X_FLU), Z(U)=上(Z_FLU)
inline const Matrix3d FluToRfu = (Matrix3d() <<
    0.0, 1.0, 0.0,
    1.0, 0.0, 0.0,
    0.0, 0.0, 1.0
).finished();

inline Matrix3d EulerToDcmNb(Degree roll, Degree pitch, Degree yaw) noexcept {
    double r = roll  * constants::kDegToRad;
    double p = pitch * constants::kDegToRad;
    double h = yaw   * constants::kDegToRad;
    double cr = std::cos(r), sr = std::sin(r);
    double cp = std::cos(p), sp = std::sin(p);
    double ch = std::cos(h), sh = std::sin(h);

    Matrix3d Cnb;
    Cnb(0,0) =  cr*ch + sr*sp*sh;  Cnb(0,1) = -cr*sh + sr*sp*ch;  Cnb(0,2) = -sr*cp;
    Cnb(1,0) =  cp*sh;             Cnb(1,1) =  cp*ch;             Cnb(1,2) =  sp;
    Cnb(2,0) =  sr*ch - cr*sp*sh;  Cnb(2,1) = -sr*sh - cr*sp*ch;  Cnb(2,2) =  cr*cp;
    return Cnb;
}

inline void DcmToEuler(const Matrix3d& Cnb, Degree& roll, Degree& pitch, Degree& yaw) noexcept {
    roll  = std::atan(-Cnb(0,2) / Cnb(2,2));
    pitch = std::atan2( Cnb(1,2), std::sqrt(Cnb(1,0)*Cnb(1,0) + Cnb(1,1)*Cnb(1,1)));
    yaw   = std::atan( Cnb(1,0) / Cnb(1,1));

    roll  *= constants::kRadToDeg;
    pitch *= constants::kRadToDeg;
    yaw   *= constants::kRadToDeg;

    if (Cnb(1,1) < 0)           yaw += 180.0;
    else if (Cnb(1,0) < 0)      yaw += 360.0;

    if (Cnb(2,2) < 0) {
        if (Cnb(0,2) > 0) roll = -(180.0 - roll);
        if (Cnb(0,2) < 0) roll = 180.0 + roll;
    }
}

inline Quatd EulerToQuat(Degree roll, Degree pitch, Degree yaw) noexcept {
    double r = roll * constants::kDegToRad * 0.5;
    double p = pitch * constants::kDegToRad * 0.5;
    double h = yaw * constants::kDegToRad * 0.5;
    double cr = std::cos(r), sr = std::sin(r);
    double cp = std::cos(p), sp = std::sin(p);
    double ch = std::cos(h), sh = std::sin(h);
    return Quatd(
        ch*cp*cr + sh*sp*sr,
        ch*sp*cr + sh*cp*sr,
        ch*cp*sr - sh*sp*cr,
        -sh*cp*cr + ch*sp*sr
    );
}

/// JPL 惯例四元数 → C_n^b 方向余弦矩阵
inline Matrix3d QuatToDcmNb(const Quatd& q) noexcept {
    double q0 = q.w(), q1 = q.x(), q2 = q.y(), q3 = q.z();
    Matrix3d Cnb;
    Cnb(0,0) = q1*q1 + q0*q0 - q3*q3 - q2*q2;
    Cnb(0,1) = 2.0 * (q1*q2 + q0*q3);
    Cnb(0,2) = 2.0 * (q1*q3 - q0*q2);
    Cnb(1,0) = 2.0 * (q1*q2 - q0*q3);
    Cnb(1,1) = q2*q2 - q3*q3 + q0*q0 - q1*q1;
    Cnb(1,2) = 2.0 * (q2*q3 + q0*q1);
    Cnb(2,0) = 2.0 * (q1*q3 + q0*q2);
    Cnb(2,1) = 2.0 * (q2*q3 - q0*q1);
    Cnb(2,2) = q3*q3 - q2*q2 - q1*q1 + q0*q0;
    return Cnb;
}
