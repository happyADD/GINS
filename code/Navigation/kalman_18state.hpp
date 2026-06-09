#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"
#include "system_model.hpp"
#include <cmath>
#include <iostream>

namespace gnss_ins::filter {

class Kalman18StateFilter {
public:
    void Initialize(const NavigationState& init_nav, const FilterConfig& cfg) {
        config_ = cfg;
        double lat_rad = init_nav.latitude * constants::kDegToRad;
        double h = init_nav.altitude;
        double Rm = earth::MeridianRadius(lat_rad);
        double Rn = earth::PrimeVerticalRadius(lat_rad);
        double cl = std::cos(lat_rad);
        double arcsec_to_rad = constants::kPi / (3600.0 * 180.0);

        // 初始标准差 (对应 kalm_gps_init.m:30-31)
        Vector18d Xerr0;
        Xerr0(0) = 150.0 * arcsec_to_rad;   // φ_E
        Xerr0(1) = 150.0 * arcsec_to_rad;   // φ_N
        Xerr0(2) = 300.0 * arcsec_to_rad;   // φ_U
        Xerr0(3) = 0.6;                      // δVe
        Xerr0(4) = 0.6;                      // δVn
        Xerr0(5) = 0.6;                      // δVu
        Xerr0(6) = 50.0 / (Rm + h);          // δLat (rad)
        Xerr0(7) = 50.0 / (Rn + h) / cl;     // δLon (rad)
        Xerr0(8) = 50.0;                     // δh
        Xerr0(9)  = 0.1 * arcsec_to_rad;     // ε_bx
        Xerr0(10) = 0.1 * arcsec_to_rad;     // ε_by
        Xerr0(11) = 0.1 * arcsec_to_rad;     // ε_bz
        Xerr0(12) = 0.1 * arcsec_to_rad;     // ε_rx
        Xerr0(13) = 0.1 * arcsec_to_rad;     // ε_ry
        Xerr0(14) = 0.1 * arcsec_to_rad;     // ε_rz
        Xerr0(15) = 1e-4 * constants::kGravity0; // ∇_x
        Xerr0(16) = 1e-4 * constants::kGravity0; // ∇_y
        Xerr0(17) = 1e-4 * constants::kGravity0; // ∇_z

        err_.P = Xerr0.array().square().matrix().asDiagonal();
        err_.x.setZero();
        ComputeStdDev(init_nav);
    }

    void Process(const NavigationState& nav, const Vector3d& Fn_proj,
                 const GpsMeasurement& gps, ImuCorrection& out_correction) {
        // 1. 时间更新
        TimeUpdate(nav, Fn_proj);

        // 2. 量测更新
        if (gps.valid) {
            auto meas = BuildMeasurement(nav, gps);
            MeasurementUpdate(meas);
        }

        // 3. 计算标准差
        ComputeStdDev(nav);

        // 4. 输出 IMU 误差补偿量
        out_correction.gyro_bias(0) = err_.x(9) + err_.x(12);
        out_correction.gyro_bias(1) = err_.x(10) + err_.x(13);
        out_correction.gyro_bias(2) = err_.x(11) + err_.x(14);
        out_correction.accel_bias(0) = err_.x(15);
        out_correction.accel_bias(1) = err_.x(16);
        out_correction.accel_bias(2) = err_.x(17);
    }

    const ErrorState& error_state() const noexcept { return err_; }
    const Vector18d& std_dev() const noexcept { return err_.std_dev; }
    void ResetState() noexcept { err_.x.setZero(); }

private:
    ErrorState err_;
    FilterConfig config_;

    void TimeUpdate(const NavigationState& nav, const Vector3d& Fn_proj) {
        double T_D = config_.discrete_period;
        auto F = system_model::BuildF(nav, Fn_proj, nav.roll, nav.pitch, nav.yaw, config_);
        auto G = system_model::BuildG(nav.roll, nav.pitch, nav.yaw);
        auto Phi = system_model::DiscretizePhi(F, T_D);
        auto Gamma = system_model::DiscretizeGamma(F, G, T_D);
        auto W9 = system_model::BuildProcessNoiseStd(config_, T_D);
        Eigen::Matrix<double, 9, 9> Q;
        Q.setZero();
        for (int i = 0; i < 9; ++i) Q(i,i) = W9(i) * W9(i);

        err_.x = Phi * err_.x;
        err_.P = Phi * err_.P * Phi.transpose() + Gamma * Q * Gamma.transpose();
    }

    bool MeasurementUpdate(const MeasurementModel& meas) {
        auto& H = meas.H;
        auto& R = meas.R;
        auto& Z = meas.Z;

        // Kalman 增益
        Eigen::Matrix<double, 7, 7> S = H * err_.P * H.transpose() + R;
        Eigen::Matrix<double, 18, 7> K = err_.P * H.transpose() * S.inverse();

        // 状态更新
        err_.x = err_.x + K * (Z - H * err_.x);

        // Joseph 形式协方差更新
        Matrix18d I_KH = Matrix18d::Identity() - K * H;
        err_.P = I_KH * err_.P * I_KH.transpose() + K * R * K.transpose();

        return true;
    }

    MeasurementModel BuildMeasurement(const NavigationState& nav, const GpsMeasurement& gps) const {
        MeasurementModel m;
        double lat_rad = nav.latitude * constants::kDegToRad;
        double h = nav.altitude;
        double Rm = earth::MeridianRadius(lat_rad);
        double Rn = earth::PrimeVerticalRadius(lat_rad);
        double cl = std::cos(lat_rad);

        // === 位置量测 (rows 0-2) ===
        m.H.block<3,3>(0,6) = Eigen::DiagonalMatrix<double,3>(Rm, Rn * cl, 1.0);
        m.Z(0) = (nav.latitude  - gps.latitude)  * constants::kDegToRad * (Rm + h);  // 纬度差→米
        m.Z(1) = (nav.longitude - gps.longitude) * constants::kDegToRad * (Rn + h) * cl; // 经度差→米
        m.Z(2) = nav.altitude  - gps.altitude;
        m.R(0,0) = 0.4 * 0.4; m.R(1,1) = 0.4 * 0.4; m.R(2,2) = 0.1 * 0.1;

        // === 速度量测 (rows 3-5) ===
        m.H.block<3,3>(3,3) = Matrix3d::Identity();
        m.Z.segment<3>(3) = nav.velo_ned - gps.velo_ned;
        m.R.block<3,3>(3,3) = Matrix3d::Identity() * (0.2 * 0.2);

        // === 侧向速度约束 (row 6) ===
        double r = nav.roll * constants::kDegToRad;
        double p = nav.pitch * constants::kDegToRad;
        double hd = nav.yaw * constants::kDegToRad;
        double cr = std::cos(r), sr = std::sin(r);
        double cp = std::cos(p), sp = std::sin(p);
        double ch = std::cos(hd), sh = std::sin(hd);

        Matrix3d Cnb = transform::EulerToDcmNb(nav.roll, nav.pitch, nav.yaw);
        Vector3d Vb = Cnb * nav.velo_ned;

        m.H(6,0) = 0.0;
        m.H(6,1) = Vb(2);  // Vz_b
        m.H(6,2) = -Vb(1); // -Vy_b
        m.H(6,3) = cr*ch + sr*sp*ch;   // Cnb(0,0) 简化
        m.H(6,4) = -cr*sp + sp*sr*ch;  // Cnb(0,1) 简化 (与MATLAB一致)
        m.H(6,5) = 0.0;

        m.Z(6) = Vb(0); // Vx_b - 0
        m.R(6,6) = 0.028 * 0.028;

        return m;
    }

    void ComputeStdDev(const NavigationState& nav) {
        double lat_rad = nav.latitude * constants::kDegToRad;
        double h = nav.altitude;
        double Rm = earth::MeridianRadius(lat_rad);
        double Rn = earth::PrimeVerticalRadius(lat_rad);
        double cl = std::cos(lat_rad);

        err_.std_dev(0) = std::sqrt(err_.P(0,0)) * constants::kRadToDeg * 3600.0;  // arcsec
        err_.std_dev(1) = std::sqrt(err_.P(1,1)) * constants::kRadToDeg * 3600.0;
        err_.std_dev(2) = std::sqrt(err_.P(2,2)) * constants::kRadToDeg * 3600.0;
        err_.std_dev(3) = std::sqrt(err_.P(3,3));  // m/s
        err_.std_dev(4) = std::sqrt(err_.P(4,4));
        err_.std_dev(5) = std::sqrt(err_.P(5,5));
        err_.std_dev(6) = std::sqrt(err_.P(6,6)) * (Rm + h);  // m (δLat)
        err_.std_dev(7) = std::sqrt(err_.P(7,7)) * (Rn + h) * cl;  // m (δLon)
        err_.std_dev(8) = std::sqrt(err_.P(8,8));  // m
        err_.std_dev(9)  = std::sqrt(err_.P(9,9))  * constants::kRadToDeg * 3600.0; // deg/h
        err_.std_dev(10) = std::sqrt(err_.P(10,10)) * constants::kRadToDeg * 3600.0;
        err_.std_dev(11) = std::sqrt(err_.P(11,11)) * constants::kRadToDeg * 3600.0;
        err_.std_dev(12) = std::sqrt(err_.P(12,12)) * constants::kRadToDeg * 3600.0;
        err_.std_dev(13) = std::sqrt(err_.P(13,13)) * constants::kRadToDeg * 3600.0;
        err_.std_dev(14) = std::sqrt(err_.P(14,14)) * constants::kRadToDeg * 3600.0;
        err_.std_dev(15) = std::sqrt(err_.P(15,15)) / constants::kGravity0;  // g
        err_.std_dev(16) = std::sqrt(err_.P(16,16)) / constants::kGravity0;
        err_.std_dev(17) = std::sqrt(err_.P(17,17)) / constants::kGravity0;
    }
};

} // namespace gnss_ins::filter
