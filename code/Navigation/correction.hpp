#pragma once
#include "types.hpp"
#include "coordinate.hpp"

namespace gnss_ins::filter::correction {

inline void ApplyFull(const Vector18d& err_x, NavigationState& nav, ImuCorrection& imu_corr) {
    // 速度校正
    nav.velo_ned(0) -= err_x(3);
    nav.velo_ned(1) -= err_x(4);
    nav.velo_ned(2) -= err_x(5);

    // 位置校正 (注意: δLat=X(6), δLon=X(7))
    nav.latitude  -= err_x(6) * constants::kRadToDeg;   // δLat
    nav.longitude -= err_x(7) * constants::kRadToDeg;   // δLon
    nav.altitude  -= err_x(8);

    // 姿态校正 (通过失准角构造校正矩阵)
    double phi_e = err_x(0), phi_n = err_x(1), phi_u = err_x(2);

    // C_n^c (计算坐标系 → 导航坐标系 的小角度校正)
    // C_c^n ≈ I - [φ×]
    // C_n^b_corrected = (C_c^n * C_b^n)^T? 
    // MATLAB approach: Cbn = (Ccn' * Cbc')' where Cbc is old C_n^b
    Matrix3d Cbc = transform::EulerToDcmNb(nav.roll, nav.pitch, nav.yaw);
    
    // C_c^n = I + [φ×] (skew-symmetric)
    Matrix3d Ccn;
    Ccn <<  1.0,   phi_u, -phi_n,
           -phi_u, 1.0,    phi_e,
            phi_n, -phi_e,  1.0;

    // C_n^b corrected = (Ccn' * Cbc')' = Cbc * Ccn
    Matrix3d Cbn_corrected = (Ccn.transpose() * Cbc.transpose()).transpose();

    // 提取姿态角
    transform::DcmToEuler(Cbn_corrected, nav.roll, nav.pitch, nav.yaw);

    // IMU 误差累积
    imu_corr.gyro_bias(0) += err_x(9)  + err_x(12);
    imu_corr.gyro_bias(1) += err_x(10) + err_x(13);
    imu_corr.gyro_bias(2) += err_x(11) + err_x(14);
    imu_corr.accel_bias(0) += err_x(15);
    imu_corr.accel_bias(1) += err_x(16);
    imu_corr.accel_bias(2) += err_x(17);
}

} // namespace gnss_ins::filter::correction
