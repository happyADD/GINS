#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cstddef>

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

// ==================== 配置 (→ config.hpp) ====================
#include "config.hpp"

// 兼容性别名 — 已有代码通过 constants::k* 引用，自动转发到 config::physics::
namespace constants {
    constexpr double kDegToRad  = config::physics::kDegToRad;
    constexpr double kRadToDeg  = config::physics::kRadToDeg;
    constexpr double kRe        = config::physics::kRe;
    constexpr double kF         = config::physics::kF;
    constexpr double kWie       = config::physics::kWie;
    constexpr double kGravity0  = config::physics::kGravity0;
    constexpr double kPi        = config::physics::kPi;
}

// ==================== IMU 单次采样数据（算法内部，已转 RFU） ====================
struct ImuSample {
    Second   timestamp;
    Vector3d gyro;    // deg/s, b系 RFU
    Vector3d accel;   // m/s², b系 RFU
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

// ==================== 量测模型 ====================
struct MeasurementModel {
    Eigen::Matrix<double, 6, 18> H = Eigen::Matrix<double, 6, 18>::Zero();
    Eigen::Matrix<double, 6, 6>  R = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1>  Z = Eigen::Matrix<double, 6, 1>::Zero();
};
