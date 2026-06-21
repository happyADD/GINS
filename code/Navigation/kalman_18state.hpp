#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"
#include "system_model.hpp"
#include <cmath>
#include "DebugLog.h"

class Kalman18StateFilter {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    void Initialize(const NavigationState& init_nav) {
        double lat_rad = init_nav.latitude * constants::kDegToRad;
        double h = init_nav.altitude;
        double Rm = EarthMeridianRadius(lat_rad);
        double Rn = EarthPrimeVerticalRadius(lat_rad);
        double cl = std::cos(lat_rad);
        double arcsec = constants::kPi / (3600.0 * 180.0);
        double dph_to_rps = constants::kPi / (3600.0 * 180.0 * 3600.0);  // deg/hr → rad/s
        double g = constants::kGravity0;

        Vector18d Xerr0;
        Xerr0(0)  = config::filter_init::kAttErrE_arcsec * arcsec;  // φ_E
        Xerr0(1)  = config::filter_init::kAttErrN_arcsec * arcsec;  // φ_N
        Xerr0(2)  = config::filter_init::kAttErrU_arcsec * arcsec;  // φ_U
        Xerr0(3)  = config::filter_init::kVelErr_mps;               // δVe
        Xerr0(4)  = config::filter_init::kVelErr_mps;               // δVn
        Xerr0(5)  = config::filter_init::kVelErr_mps;               // δVu
        Xerr0(6)  = config::filter_init::kPosErr_m / (Rm + h);      // δLat (rad)
        Xerr0(7)  = config::filter_init::kPosErr_m / (Rn + h) / cl; // δLon
        Xerr0(8)  = config::filter_init::kPosErr_m;                 // δh (m)
        Xerr0(9)  = config::filter_init::kGyroBias_dph * dph_to_rps;   // ε_bx
        Xerr0(10) = config::filter_init::kGyroBias_dph * dph_to_rps;   // ε_by
        Xerr0(11) = config::filter_init::kGyroBias_dph * dph_to_rps;   // ε_bz
        Xerr0(12) = config::filter_init::kGyroDrift_dph * dph_to_rps;  // ε_rx
        Xerr0(13) = config::filter_init::kGyroDrift_dph * dph_to_rps;  // ε_ry
        Xerr0(14) = config::filter_init::kGyroDrift_dph * dph_to_rps;  // ε_rz
        Xerr0(15) = config::filter_init::kAccBias_ug * 1e-6 * g;       // ∇_ax
        Xerr0(16) = config::filter_init::kAccBias_ug * 1e-6 * g;       // ∇_ay
        Xerr0(17) = config::filter_init::kAccBias_ug * 1e-6 * g;       // ∇_az

        err_.P = Xerr0.array().square().matrix().asDiagonal();
        err_.x.setZero();
        ComputeStdDev(init_nav);
        NAV_LOG(LOG_LVL_INFO, "KF init: P_diag(att)=%.2e vel=%.2e pos=%.2e",
                std::sqrt(err_.P(0,0) + err_.P(1,1) + err_.P(2,2)),
                std::sqrt(err_.P(3,3) + err_.P(4,4) + err_.P(5,5)),
                std::sqrt(err_.P(6,6) + err_.P(7,7) + err_.P(8,8)));
    }

    /// 仅执行量测更新与偏差提取，不执行时间预测（由 ProcessImu 驱动 TimeUpdate）
    void ProcessMeasurementOnly(const NavigationState& nav, const GpsMeasurement& gps,
                                ImuCorrection& out_correction) {
        if (gps.valid) {
            auto meas = BuildMeasurement(nav, gps);
            MeasurementUpdate(meas);
        }
        ComputeStdDev(nav);
        out_correction.gyro_bias(0)  = err_.x(9)  + err_.x(12);
        out_correction.gyro_bias(1)  = err_.x(10) + err_.x(13);
        out_correction.gyro_bias(2)  = err_.x(11) + err_.x(14);
        out_correction.accel_bias(0) = err_.x(15);
        out_correction.accel_bias(1) = err_.x(16);
        out_correction.accel_bias(2) = err_.x(17);
    }

    /// 零速修正（ZUPT）— 以当前导航速度为量测，σ=1e-4 m/s
    /// 仅作用于速度误差状态（3-5），K≈0.9997 一阶速度归零
    void ZeroVelocityUpdate(const NavigationState& nav) {
        Eigen::Matrix<double, 3, 18> H;
        H.setZero();
        H(0, 3) = 1.0;  H(1, 4) = 1.0;  H(2, 5) = 1.0;

        double zupt_var = config::measurement_noise::kZuptVelStd_mps
                         * config::measurement_noise::kZuptVelStd_mps;
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * zupt_var;
        Vector3d Z = nav.velo_ned;

        Eigen::Matrix<double, 3, 18> HP = H * err_.P;
        Eigen::Matrix3d S = HP * H.transpose() + R;
        Eigen::Matrix<double, 18, 3> K = err_.P * H.transpose() * S.inverse();

        err_.x += K * (Z - H * err_.x);

        Matrix18d I_KH = Matrix18d::Identity() - K * H;
        Matrix18d tmp = I_KH * err_.P;
        err_.P.noalias() = tmp * I_KH.transpose() + K * R * K.transpose();
        err_.P = 0.5 * (err_.P + err_.P.transpose());
    }

    const ErrorState& error_state() const noexcept { return err_; }
    const Vector18d&   std_dev()    const noexcept { return err_.std_dev; }
    void ResetState() noexcept { err_.x.setZero(); }

private:
    ErrorState    err_;
    /* 预分配矩阵缓冲区 — 避免 ProcessImu 100Hz 路径上的栈分配 (≈12 KB → .bss) */
    Matrix18d                     scratch_F_;     // 2592 B  BuildFInto 输出 + DiscretizePhi 输入
    Matrix18d                     scratch_Phi_;   // 2592 B  DiscretizePhi 输出
    Matrix18d                     scratch_ident_; // 2592 B  Discretize* 的 I 矩阵
    Matrix18d                     scratch_F2_;    // 2592 B  DiscretizeGamma 的 F² 临时量
    Eigen::Matrix<double, 18, 9>  scratch_G_in_;  // 1296 B  BuildGInto 输出，DiscretizeGamma 输入（只读）
    Eigen::Matrix<double, 18, 9>  scratch_G_out_; // 1296 B  DiscretizeGamma 输出（Gamma）

    /* ── TimeUpdate ── */
    Eigen::Matrix<double,9,9>       scratch_Q_;     // 648 B  过程噪声 Q
    Vector18d                     scratch_W9_;    // 144 B  BuildProcessNoiseW9 输出
    Matrix18d                     scratch_PhiP_;  // 2592 B Phi*P*Phiᵀ 临时量
    Eigen::Matrix<double,18,9>      scratch_GQ_;    // 1296 B G_out*Q 临时量

    /* ── MeasurementUpdate ── */
    Eigen::Matrix<double,6,18>      scratch_HP_;    // 864 B H*P 临时量
    Eigen::Matrix<double,6,6>       scratch_S_;     // 288 B  S = H*P*Hᵀ + R
    Eigen::Matrix<double,18,6>      scratch_K_;     // 864 B 卡尔曼增益 K
    Matrix18d                     scratch_I_KH_;  // 2592 B I−K*H 临时量
    Matrix18d                     scratch_IKHP_;  // 2592 B (I−K*H)*P*(I−K*H)ᵀ 临时量
    Eigen::Matrix<double,18,6>      scratch_KR_;    // 864 B K*R 临时量

public:
    void TimeUpdate(const NavigationState& nav, const Vector3d& Fn_proj, Second dt) {
        double T_D = dt;

        BuildFInto(scratch_F_, nav, Fn_proj, nav.roll, nav.pitch, nav.yaw);
        BuildGInto(scratch_G_in_, nav.roll, nav.pitch, nav.yaw);

        DiscretizePhi(scratch_Phi_, scratch_F_, T_D, scratch_ident_);
        DiscretizeGamma(scratch_G_out_, scratch_F_, scratch_G_in_, T_D, scratch_ident_, scratch_F2_);

        BuildProcessNoiseW9Into(scratch_W9_, T_D);
        scratch_Q_.setZero();
        for (int i = 0; i < 9; ++i) scratch_Q_(i,i) = scratch_W9_(i) * scratch_W9_(i);

        err_.x = scratch_Phi_ * err_.x;
        scratch_PhiP_.noalias() = scratch_Phi_ * err_.P;
        scratch_GQ_.noalias()  = scratch_G_out_ * scratch_Q_;
        err_.P.noalias() = scratch_PhiP_ * scratch_Phi_.transpose()
                         + scratch_GQ_ * scratch_G_out_.transpose();
    }

private:
    void MeasurementUpdate(const MeasurementModel& meas) {
        auto& H = meas.H; auto& R = meas.R; auto& Z = meas.Z;

        /* 链式矩阵积全部写入 scratch 成员 — 零栈临时量 */
        scratch_HP_.noalias()  = H * err_.P;
        scratch_S_             = scratch_HP_ * H.transpose() + R;
        scratch_K_.noalias()   = err_.P * H.transpose() * scratch_S_.inverse();

        err_.x += scratch_K_ * (Z - H * err_.x);

        scratch_I_KH_ = Matrix18d::Identity() - scratch_K_ * H;
        scratch_IKHP_.noalias() = scratch_I_KH_ * err_.P;
        scratch_KR_.noalias()   = scratch_K_ * R;

        err_.P.noalias() = scratch_IKHP_ * scratch_I_KH_.transpose()
                         + scratch_KR_ * scratch_K_.transpose();
        err_.P = 0.5 * (err_.P + err_.P.transpose());  // 对称化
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
        // RMC 不含海拔: 用当前导航海拔替代 → 高程创新=0, 保持系统稳定
        m.Z(2) = (std::abs(gps.altitude) < config::measurement_noise::kAltInvalidThresh)
                     ? 0.0
                     : (nav.altitude - gps.altitude);
        double vrE = config::measurement_noise::kGpsPosStdEast_m;
        double vrN = config::measurement_noise::kGpsPosStdNorth_m;
        double vrU = config::measurement_noise::kGpsPosStdUp_m;
        m.R(0,0)=vrE*vrE; m.R(1,1)=vrN*vrN; m.R(2,2)=vrU*vrU;

        // 速度量测
        m.H.block<3,3>(3,3) = Matrix3d::Identity();
        m.Z.segment<3>(3) = nav.velo_ned - gps.velo_ned;
        double vrVel = config::measurement_noise::kGpsVelStd_mps;
        m.R.block<3,3>(3,3) = Matrix3d::Identity() * (vrVel * vrVel);
        m.R(5,5) = config::measurement_noise::kGpsVelUpIgnore;  // V_u 不可用 — 极高噪声让 KF 忽略此项观测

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
