#pragma once
#include <cmath>

/// =========================================================================
/// GNSS-IMU 融合算法集中配置
/// 所有可调参数集中于此文件，改参数只需改这里 → 重编译即可
/// =========================================================================
namespace config {

// ==========================================================================
// 1. 物理常数 (WGS-84 椭球模型)
// ==========================================================================
namespace physics {
    constexpr double kDegToRad  = 0.017453292519943295;   // 度 → 弧度 (π/180)
    constexpr double kRadToDeg  = 57.29577951308232;      // 弧度 → 度 (180/π)
    constexpr double kPi        = 3.141592653589793;      // π
    constexpr double kRe        = 6378137.0;              // 地球长半轴 (m)
    constexpr double kF         = 1.0 / 298.257;          // 地球扁率
    constexpr double kWie       = 7.292115147e-5;         // 地球自转角速率 (rad/s)
    constexpr double kGravity0  = 9.8403698;              // 参考重力加速度 (m/s²)
}

// ==========================================================================
// 2. 初始参考位置 (粗对准/启动阶段使用)
// ==========================================================================
namespace initial {
    constexpr double kLatitude  = 31.4140;   // 度 (上海)
    constexpr double kLongitude = 121.4730;  // 度
    constexpr double kAltitude  = 30.0;      // 米
}

// ==========================================================================
// 3. 滤波器初始化协方差 P₀ (约瑟夫形式: P = diag(σ²))
// ==========================================================================
namespace filter_init {
    constexpr double kAttErrE_arcsec  = 150.0;    // 东向姿态误差　　 (角秒)
    constexpr double kAttErrN_arcsec  = 150.0;    // 北向姿态误差　　 (角秒)
    constexpr double kAttErrU_arcsec  = 300.0;    // 天向姿态误差　　 (角秒, 航向放宽 2 倍)
    constexpr double kVelErr_mps      = 0.6;      // 速度误差　　　　 (m/s)
    constexpr double kPosErr_m        = 50.0;     // 位置误差　　　　 (m)
    constexpr double kGyroBias_dph    = 0.1;      // 陀螺常值零偏　　 (deg/hr)
    constexpr double kGyroDrift_dph   = 0.1;      // 陀螺漂移率　　　 (deg/hr)
    constexpr double kAccBias_ug      = 100.0;    // 加速度计常值零偏 (µg)
}

// ==========================================================================
// 4. 过程噪声 Q — 驱动卡尔曼滤波时间预测的协方差增长
// ==========================================================================
namespace process_noise {
    constexpr double kAttRW_arcsec_per_rtHz = 1.0;   // 姿态角度随机游走 (arcsec/√Hz)
    constexpr double kAttU_factor           = 0.5;   // 天向姿态随机游走相对于水平的缩放
    constexpr double kGyroRWS_arcsec        = 0.1;   // 陀螺速率随机游走稳态幅度 (arcsec)
    constexpr double kAccRWS_ratio          = 1e-4;  // 加速度计随机游走 (×g₀) → ≈100 µg

    // 一阶高斯-马尔可夫相关时间
    constexpr double kTauGyro_s = 3600.0;            // 陀螺零偏相关时间 (s)
    constexpr double kTauAcc_s  = 1800.0;            // 加速度计零偏相关时间 (s)
}

// ==========================================================================
// 5. 量测噪声 R — 控制对 GPS / ZUPT 量测的信任程度
//     R 越小 = 越信任量测 → 卡尔曼增益越大 → 创新权重越高
// ==========================================================================
namespace measurement_noise {
    // GPS 位置量测标准差
    constexpr double kGpsPosStdEast_m  = 0.4;     // 东向 σ (m)
    constexpr double kGpsPosStdNorth_m = 0.4;     // 北向 σ (m)
    constexpr double kGpsPosStdUp_m    = 0.01;     // 天向 σ (m)
    // GPS 速度量测标准差
    constexpr double kGpsVelStd_mps    = 0.2;     // 水平速度 σ (m/s)
    constexpr double kGpsVelUpIgnore   = 1e6;     // 天向速度方差 → 忽略 (RMC 无 V_u)

    // ZUPT 零速修正
    constexpr double kZuptVelStd_mps   = 1e-4;    // ZUPT 速度 σ (m/s)

    // 海拔有效性阈值 (RMC 不提供海拔, |altitude| < 阈值 → 视为无效)
    constexpr double kAltInvalidThresh = 1e-6;     // m
}

// ==========================================================================
// 6. 时间与节拍参数
// ==========================================================================
namespace timing {
    constexpr double kImuDtDefault_s     = 0.1;      // 默认 IMU 采样间隔 (s)
    constexpr double kImuDtMax_s         = 0.5;      // IMU dt 跳变截断阈值 (s)
    constexpr double kAlignDuration_ms   = 5000;     // 粗对准时长 (ms)
    constexpr double kZuptDuration_ms    = 10;       // ZUPT 时长 (ms) — 1 个样本质速归零
    constexpr double kMainLoopDelay_ms   = 5;        // 主循环轮询延迟 (ms) → 200 Hz
    constexpr int    kLcdUpdatePeriod    = 80;       // LCD 更新周期 (主循环迭代次数)
    constexpr double kMeasurementInterval_s = 0.5;   // GPS 量测间隔 (s)
}

// ==========================================================================
// 7. 数值稳定性阈值
// ==========================================================================
namespace stability {
    constexpr double kQuatNormThreshold  = 1e-15;    // 四元数更新旋转矢量范数下限
    constexpr double kYawMax             = 360.0;    // 航向上限 (度)
    constexpr double kYawMin             = 0.0;      // 航向下限 (度)
}

} // namespace config
