#pragma once
#include "types.hpp"
#include "earth_model.hpp"
#include "coordinate.hpp"
#include "attitude.hpp"
#include "velocity.hpp"
#include "position.hpp"
#include "kalman_18state.hpp"
#include "correction.hpp"

/// 导航引擎：实时单样本处理，无 STL 依赖，全静态分配
class NavigationEngine {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    void Initialize(Degree init_lat, Degree init_lon, Meter init_alt,
                    Degree init_roll, Degree init_pitch, Degree init_yaw,
                    const FilterConfig& cfg = FilterConfig{}) {
        nav_.latitude  = init_lat;
        nav_.longitude = init_lon;
        nav_.altitude  = init_alt;
        nav_.roll      = init_roll;
        nav_.pitch     = init_pitch;
        nav_.yaw       = init_yaw;
        nav_.velo_ned.setZero();

        att_updater_.Initialize(init_roll, init_pitch, init_yaw);
        kf_main_.Initialize(nav_, cfg);
    }

    /// 每个 IMU 样本调用一次（10 Hz）
    /// gyro: deg/s (RFU), accel: m/s² (RFU)
    /// do_zupt: 静态零速修正（ZUPT 阶段启用）
    void ProcessImu(Second dt, const Vector3d& gyro_rfu_degps, const Vector3d& accel_rfu_mpss,
                    bool do_zupt = false) {
        // IMU 误差补偿
        Vector3d gyro  = gyro_rfu_degps - imu_corr_.gyro_bias * constants::kRadToDeg;
        Vector3d accel = accel_rfu_mpss - imu_corr_.accel_bias;

        // 1. 姿态更新（单子样，每步执行；必须在速度更新前，确保投影矩阵为最新）
        att_updater_.Accumulate(dt, gyro, nav_);
        att_updater_.UpdateQuaternion(nav_);

        // 2. 速度与位置更新（此时 nav_.roll / pitch / yaw 已是最新）
        VelocityUpdate(dt, accel, nav_);
        PositionUpdate(dt, nav_);

        // 航向归一化
        while (nav_.yaw > 360.0) nav_.yaw -= 360.0;
        while (nav_.yaw < 0.0)   nav_.yaw += 360.0;

        // KF 时间更新 — 每 IMU 步预测，确保 P 按实际 dt 增长
        {
            Matrix3d Cnb = EulerToDcmNb(nav_.roll, nav_.pitch, nav_.yaw);
            Vector3d Fn_proj = Cnb.transpose() * accel;
            kf_main_.TimeUpdate(nav_, Fn_proj, dt);
        }

        // ZUPT 零速修正 — 以当前导航速度为量测，闭环反馈
        if (do_zupt) {
            kf_main_.ZeroVelocityUpdate(nav_);
            ApplyCorrection(kf_main_.error_state().x, nav_, imu_corr_);
            kf_main_.ResetState();
            att_updater_.SyncQuaternion(nav_.roll, nav_.pitch, nav_.yaw);
        }

        t_since_gps_ += dt;
    }

    /// 每个 GPS 样本调用一次（2 Hz），仅做量测更新（TimeUpdate 由 ProcessImu 驱动）
    void ProcessGps(const GpsMeasurement& gps) {
        if (!gps.valid) return;

        ImuCorrection kf_corr;
        kf_main_.ProcessMeasurementOnly(nav_, gps, kf_corr);

        // 闭环反馈校正
        ApplyCorrection(kf_main_.error_state().x, nav_, imu_corr_);
        kf_main_.ResetState();
        att_updater_.SyncQuaternion(nav_.roll, nav_.pitch, nav_.yaw);

        t_since_gps_ = 0.0;
    }

    // 查询接口
    Degree  roll()      const noexcept { return nav_.roll; }
    Degree  pitch()     const noexcept { return nav_.pitch; }
    Degree  yaw()       const noexcept { return nav_.yaw; }
    Degree  latitude()  const noexcept { return nav_.latitude; }
    Degree  longitude() const noexcept { return nav_.longitude; }
    Meter   altitude()  const noexcept { return nav_.altitude; }
    Vector3d velocity() const noexcept { return nav_.velo_ned; }
    const Vector18d& std_dev() const noexcept { return kf_main_.std_dev(); }

    // 标准差的工程单位转换
    double std_att_deg()  const noexcept { return std::sqrt(kf_main_.std_dev()(0)); }
    double std_pos_m()    const noexcept { return std::sqrt(kf_main_.std_dev()(6)); }

private:
    NavigationState  nav_;
    ImuCorrection    imu_corr_;
    AttitudeUpdater  att_updater_;
    Kalman18StateFilter kf_main_;
    Second           t_since_gps_ = 0.0;
};
