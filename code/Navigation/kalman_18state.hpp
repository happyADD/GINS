#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"
#include "system_model.hpp"
#include <cmath>

class Kalman18StateFilter {
public:
    void Initialize(const NavigationState& init_nav, const FilterConfig& cfg) {
        config_ = cfg;
        double lat_rad = init_nav.latitude * constants::kDegToRad;
        double h = init_nav.altitude;
        double Rm = EarthMeridianRadius(lat_rad);
        double Rn = EarthPrimeVerticalRadius(lat_rad);
        double cl = std::cos(lat_rad);
        double arcsec = constants::kPi / (3600.0 * 180.0);

        Vector18d Xerr0;
        Xerr0(0)  = 150.0 * arcsec;  // φ_E
        Xerr0(1)  = 150.0 * arcsec;  // φ_N
        Xerr0(2)  = 300.0 * arcsec;  // φ_U
        Xerr0(3)  = 0.6;             // δVe
        Xerr0(4)  = 0.6;             // δVn
        Xerr0(5)  = 0.6;             // δVu
        Xerr0(6)  = 50.0 / (Rm + h); // δLat (rad)
        Xerr0(7)  = 50.0 / (Rn + h) / cl; // δLon
        Xerr0(8)  = 50.0;            // δh (m)
        Xerr0(9)  = 0.1 * arcsec;    // ε_bx
        Xerr0(10) = 0.1 * arcsec;    // ε_by
        Xerr0(11) = 0.1 * arcsec;    // ε_bz
        Xerr0(12) = 0.1 * arcsec;    // ε_rx
        Xerr0(13) = 0.1 * arcsec;    // ε_ry
        Xerr0(14) = 0.1 * arcsec;    // ε_rz
        Xerr0(15) = 1e-4 * constants::kGravity0;
        Xerr0(16) = 1e-4 * constants::kGravity0;
        Xerr0(17) = 1e-4 * constants::kGravity0;

        err_.P = Xerr0.array().square().matrix().asDiagonal();
        err_.x.setZero();
        ComputeStdDev(init_nav);
    }

    void Process(const NavigationState& nav, const Vector3d& Fn_proj,
                 const GpsMeasurement& gps, ImuCorrection& out_correction) {
        TimeUpdate(nav, Fn_proj);
        if (gps.valid) {
            auto meas = BuildMeasurement(nav, gps);
            MeasurementUpdate(meas);
        }
        ComputeStdDev(nav);
        out_correction.gyro_bias(0) = err_.x(9)  + err_.x(12);
        out_correction.gyro_bias(1) = err_.x(10) + err_.x(13);
        out_correction.gyro_bias(2) = err_.x(11) + err_.x(14);
        out_correction.accel_bias(0) = err_.x(15);
        out_correction.accel_bias(1) = err_.x(16);
        out_correction.accel_bias(2) = err_.x(17);
    }

    const ErrorState& error_state() const noexcept { return err_; }
    const Vector18d&   std_dev()    const noexcept { return err_.std_dev; }
    void ResetState() noexcept { err_.x.setZero(); }

private:
    ErrorState    err_;
    FilterConfig  config_;
    /* 预分配矩阵缓冲区 — 避免 ProcessImu 100Hz 路径上的栈分配 (≈12 KB → .bss) */
    Matrix18d                     scratch_F_;     // 2592 B  BuildFInto 输出 + DiscretizePhi 输入
    Matrix18d                     scratch_Phi_;   // 2592 B  DiscretizePhi 输出
    Matrix18d                     scratch_ident_; // 2592 B  Discretize* 的 I 矩阵
    Matrix18d                     scratch_F2_;    // 2592 B  DiscretizeGamma 的 F² 临时量
    Eigen::Matrix<double, 18, 9>  scratch_G_in_;  // 1296 B  BuildGInto 输出，DiscretizeGamma 输入（只读）
    Eigen::Matrix<double, 18, 9>  scratch_G_out_; // 1296 B  DiscretizeGamma 输出（Gamma）

public:
    void TimeUpdate(const NavigationState& nav, const Vector3d& Fn_proj) {
        double T_D = config_.discrete_period;

        BuildFInto(scratch_F_, nav, Fn_proj, nav.roll, nav.pitch, nav.yaw, config_);
        BuildGInto(scratch_G_in_, nav.roll, nav.pitch, nav.yaw);

        DiscretizePhi(scratch_Phi_, scratch_F_, T_D, scratch_ident_);
        DiscretizeGamma(scratch_G_out_, scratch_F_, scratch_G_in_, T_D, scratch_ident_, scratch_F2_);

        auto W9 = BuildProcessNoiseW9(config_, T_D);
        Eigen::Matrix<double, 9, 9> Q;
        Q.setZero();
        for (int i = 0; i < 9; ++i) Q(i,i) = W9(i) * W9(i);

        err_.x = scratch_Phi_ * err_.x;
        err_.P = scratch_Phi_ * err_.P * scratch_Phi_.transpose()
               + scratch_G_out_ * Q * scratch_G_out_.transpose();
    }

private:
    void MeasurementUpdate(const MeasurementModel& meas) {
        auto& H = meas.H; auto& R = meas.R; auto& Z = meas.Z;
        Eigen::Matrix<double, 7, 7> S = H * err_.P * H.transpose() + R;
        Eigen::Matrix<double, 18, 7> K = err_.P * H.transpose() * S.inverse();
        err_.x += K * (Z - H * err_.x);
        Matrix18d I_KH = Matrix18d::Identity() - K * H;
        err_.P = I_KH * err_.P * I_KH.transpose() + K * R * K.transpose();
        err_.P = 0.5 * (err_.P + err_.P.transpose()); // 对称化
    }

    MeasurementModel BuildMeasurement(const NavigationState& nav, const GpsMeasurement& gps) const {
        MeasurementModel m;
        double lat_rad = nav.latitude * constants::kDegToRad;
        double Rm = EarthMeridianRadius(lat_rad), Rn = EarthPrimeVerticalRadius(lat_rad);
        double cl = std::cos(lat_rad), h = nav.altitude;

        // 位置量测
        m.H.block<3,3>(0,6) = Eigen::DiagonalMatrix<double,3>(Rm, Rn * cl, 1.0);
        m.Z(0) = (nav.latitude  - gps.latitude)  * constants::kDegToRad * (Rm + h);
        m.Z(1) = (nav.longitude - gps.longitude) * constants::kDegToRad * (Rn + h) * cl;
        m.Z(2) = nav.altitude  - gps.altitude;
        m.R(0,0)=0.4*0.4; m.R(1,1)=0.4*0.4; m.R(2,2)=0.1*0.1;

        // 速度量测
        m.H.block<3,3>(3,3) = Matrix3d::Identity();
        m.Z.segment<3>(3) = nav.velo_ned - gps.velo_ned;
        m.R.block<3,3>(3,3) = Matrix3d::Identity() * (0.2 * 0.2);

        // 侧向速度约束
        Matrix3d Cnb = EulerToDcmNb(nav.roll, nav.pitch, nav.yaw);
        Vector3d Vb = Cnb * nav.velo_ned;
        m.H(6,0) = 0.0;  m.H(6,1) = Vb(2);  m.H(6,2) = -Vb(1);
        m.H(6,3) = Cnb(0,0);  m.H(6,4) = Cnb(0,1);  m.H(6,5) = 0.0;
        m.Z(6) = Vb(0);
        m.R(6,6) = 0.028 * 0.028;
        return m;
    }

    void ComputeStdDev(const NavigationState& nav) {
        double lat_rad = nav.latitude * constants::kDegToRad;
        double Rm = EarthMeridianRadius(lat_rad), Rn = EarthPrimeVerticalRadius(lat_rad);
        double cl = std::cos(lat_rad), h = nav.altitude;
        double r2d3600 = constants::kRadToDeg * 3600.0;

        err_.std_dev(0)  = std::sqrt(err_.P(0,0))  * r2d3600;
        err_.std_dev(1)  = std::sqrt(err_.P(1,1))  * r2d3600;
        err_.std_dev(2)  = std::sqrt(err_.P(2,2))  * r2d3600;
        err_.std_dev(3)  = std::sqrt(err_.P(3,3));
        err_.std_dev(4)  = std::sqrt(err_.P(4,4));
        err_.std_dev(5)  = std::sqrt(err_.P(5,5));
        err_.std_dev(6)  = std::sqrt(err_.P(6,6))  * (Rm + h);
        err_.std_dev(7)  = std::sqrt(err_.P(7,7))  * (Rn + h) * cl;
        err_.std_dev(8)  = std::sqrt(err_.P(8,8));
        err_.std_dev(9)  = std::sqrt(err_.P(9,9))  * r2d3600;
        err_.std_dev(10) = std::sqrt(err_.P(10,10)) * r2d3600;
        err_.std_dev(11) = std::sqrt(err_.P(11,11)) * r2d3600;
        err_.std_dev(12) = std::sqrt(err_.P(12,12)) * r2d3600;
        err_.std_dev(13) = std::sqrt(err_.P(13,13)) * r2d3600;
        err_.std_dev(14) = std::sqrt(err_.P(14,14)) * r2d3600;
        err_.std_dev(15) = std::sqrt(err_.P(15,15)) / constants::kGravity0;
        err_.std_dev(16) = std::sqrt(err_.P(16,16)) / constants::kGravity0;
        err_.std_dev(17) = std::sqrt(err_.P(17,17)) / constants::kGravity0;
    }
};
