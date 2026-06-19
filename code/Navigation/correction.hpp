#pragma once
#include "types.hpp"
#include "coordinate.hpp"

inline void ApplyCorrection(const Vector18d& err_x, NavigationState& nav, ImuCorrection& imu_corr) {
    nav.velo_ned(0) -= err_x(3);
    nav.velo_ned(1) -= err_x(4);
    nav.velo_ned(2) -= err_x(5);

    nav.latitude  -= err_x(6) * constants::kRadToDeg;
    nav.longitude -= err_x(7) * constants::kRadToDeg;
    nav.altitude  -= err_x(8);

    double phi_e = err_x(0), phi_n = err_x(1), phi_u = err_x(2);
    Matrix3d Cbc = EulerToDcmNb(nav.roll, nav.pitch, nav.yaw);

    Matrix3d Ccn;
    Ccn <<  1.0,   phi_u, -phi_n,
           -phi_u, 1.0,    phi_e,
            phi_n, -phi_e,  1.0;

    Matrix3d Cbn_corrected = (Ccn.transpose() * Cbc.transpose()).transpose();
    DcmToEuler(Cbn_corrected, nav.roll, nav.pitch, nav.yaw);

    imu_corr.gyro_bias(0)  += err_x(9)  + err_x(12);
    imu_corr.gyro_bias(1)  += err_x(10) + err_x(13);
    imu_corr.gyro_bias(2)  += err_x(11) + err_x(14);
    imu_corr.accel_bias(0) += err_x(15);
    imu_corr.accel_bias(1) += err_x(16);
    imu_corr.accel_bias(2) += err_x(17);
}
