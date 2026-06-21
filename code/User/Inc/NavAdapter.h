#pragma once
#include "UniTypedef.h"
#include "types.hpp"

/// ImuMsg_t（H30 原始）→ ImuSample（算法 RFU, deg/s + m/s²）
inline void ImuToSample(const ImuMsg_t& src, ImuSample& dst) {
    dst.timestamp = src.Timestamp * 0.001;  // ms → s
    // FLU → RFU
    dst.gyro.x()  = src.gyro.gyroY;    // L(Y_FLU) → R(X_RFU)
    dst.gyro.y()  = src.gyro.gyroX;    // F(X_FLU) → F(Y_RFU)
    dst.gyro.z()  = src.gyro.gyroZ;    // U → U
    dst.accel.x() = src.accel.accelY;
    dst.accel.y() = src.accel.accelX;
    dst.accel.z() = src.accel.accelZ;
}

/// GnssData_t（解析后）→ GpsMeasurement（算法）
inline void GnssToGps(const GnssData_t& src, GpsMeasurement& dst) {
    dst.timestamp = src.Timestamp * 0.001;
    dst.latitude  = src.latitude;
    dst.longitude = src.longitude;
    dst.altitude  = src.altitude;
    dst.velo_ned(0) = (double)src.velo_e;   // GPRMC 东向速度
    dst.velo_ned(1) = (double)src.velo_n;   // GPRMC 北向速度
    dst.velo_ned(2) = 0.0;                   // V_u 不可用, 由量测噪声抑制
    dst.valid     = true;
}
