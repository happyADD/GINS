#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cstddef>
#include <vector>
#include <string>

namespace gnss_ins {

// ==================== 基础类型别名 ====================
using Vector3d  = Eigen::Vector3d;
using Vector18d = Eigen::Matrix<double, 18, 1>;
using Vector9d  = Eigen::Matrix<double, 9,  1>;
using Matrix3d  = Eigen::Matrix3d;
using Matrix18d = Eigen::Matrix<double, 18, 18>;
using Matrix9d  = Eigen::Matrix<double, 9,  9>;
using Quatd     = Eigen::Quaterniond;
using Radian    = double;
using Degree    = double;
using Meter     = double;
using Second    = double;

// ==================== 常量 ====================
namespace constants {
    constexpr double kDegToRad  = 0.017453292519943295;
    constexpr double kRadToDeg  = 57.29577951308232;
    constexpr double kRe        = 6378137.0;
    constexpr double kF         = 1.0 / 298.257;
    constexpr double kWie       = 7.292115147e-5;  // rad/s
    constexpr double kGravity0  = 9.7803698;        // m/s²
    constexpr double kPi        = 3.141592653589793;
}

// ==================== IMU 单次采样数据 ====================
struct ImuSample {
    Second   timestamp;
    Vector3d gyro;    // deg/s, b系, FLU原始值
    Vector3d accel;   // 原始AD值, b系
};

// ==================== GPS 量测数据 ====================
struct GpsMeasurement {
    Second   timestamp;
    Degree   longitude;
    Degree   latitude;
    Meter    altitude;
    Vector3d velo_ned;   // Ve, Vn, Vu (m/s)
    bool     valid = false;
};

// ==================== 导航状态 ====================
struct NavigationState {
    Degree roll  = 0.0;
    Degree pitch = 0.0;
    Degree yaw   = 0.0;
    Vector3d velo_ned{0.0, 0.0, 0.0};   // Ve, Vn, Vu
    Degree  longitude = 0.0;
    Degree  latitude  = 0.0;
    Meter   altitude  = 0.0;
    Vector3d w_nbb_prev{0.0, 0.0, 0.0}; // 上一时刻 ω_{nb}^b * T (rad)
};

// ==================== 18维误差状态 ====================
struct ErrorState {
    Vector18d x = Vector18d::Zero();
    Matrix18d P = Matrix18d::Zero();
    Vector18d std_dev = Vector18d::Zero();
};

// ==================== IMU误差补偿量 ====================
struct ImuCorrection {
    Vector3d gyro_bias{0.0, 0.0, 0.0};    // rad/s
    Vector3d accel_bias{0.0, 0.0, 0.0};   // m/s²
};

// ==================== 滤波器配置 ====================
struct FilterConfig {
    Second  discrete_period = 1.0;      // T_D
    Second  measurement_interval = 0.5;

    double  init_att_err_arcsec  = 150.0;
    double  init_vel_err      = 0.6;
    double  init_pos_err_m    = 50.0;
    double  init_gyro_bias_dph = 0.1;
    double  init_acc_bias_ug  = 100.0;

    double  gyro_rw_arcsec     = 1.0;
    double  acc_rw_ug          = 100.0;

    double  tau_gyro  = 3600.0;
    double  tau_acc   = 1800.0;

    double  gps_pos_std_east  = 0.4;
    double  gps_pos_std_north = 0.4;
    double  gps_pos_std_up    = 0.1;
    double  gps_vel_std       = 0.2;

    double  lateral_vel_std   = 0.028;
    double  zupt_vel_std      = 0.001;
};

// ==================== 数据集 ====================
struct Dataset {
    std::vector<ImuSample>      imu_samples;
    std::vector<GpsMeasurement> gps_measurements;
    std::vector<NavigationState> ground_truth;
    std::vector<Degree>         heading_ref;
};

// ==================== 量测模型 ====================
struct MeasurementModel {
    Eigen::Matrix<double, 7, 18> H = Eigen::Matrix<double, 7, 18>::Zero();
    Eigen::Matrix<double, 7, 7>  R = Eigen::Matrix<double, 7, 7>::Zero();
    Eigen::Matrix<double, 7, 1>  Z = Eigen::Matrix<double, 7, 1>::Zero();
};

} // namespace gnss_ins
