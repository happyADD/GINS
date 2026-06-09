#ifndef FUSION_TASK_HPP
#define FUSION_TASK_HPP

#include "cmsis_os.h"
// #include "UniTypedef.h" // 假设 ImuMsg_t 和 GnssFix_t 定义在此文件中
#include "task.h"
#include "queue.h"
#include "LcdDriver.h"
// ---------------------------------------------------------
// C 语言接口暴露区 (供给 RTOS 和底层外设中断调用)
// ---------------------------------------------------------
#ifdef __cplusplus
extern "C" {
#endif

// FreeRTOS 任务入口
void StartFusionTask(void *argument);

// 外部引用的队列句柄 (需在 main.c 或 freertos.c 中定义)
extern QueueHandle_t imuDataQueueHandle;
extern QueueHandle_t GNSSDataQueueHandle;

// 为了代码完整性，这里做前置结构体声明（实际应在 UniTypedef.h 中）
typedef struct {
    float ax, ay, az; // 加速度 m/s^2
    float gx, gy, gz; // 角速度 rad/s
} ImuMsg_t;

typedef struct {
    float x, y, z;    // 本地坐标系位置 m
    float vx, vy, vz; // 速度 m/s
    uint8_t fixType;  // 定位状态
} GnssFix_t;

#ifdef __cplusplus
}
#endif

// ---------------------------------------------------------
// C++ 算法核心区 (仅对 C++ 编译器可见)
// ---------------------------------------------------------
#ifdef __cplusplus
#include <Eigen/Dense>

class FusionEngine
{
public:
    FusionEngine();
    
    // 核心滤波接口
    void Predict(const ImuMsg_t &imu);
    void Update(const GnssFix_t &gnss);

private:
    // 辅助数学函数：向量转反对称矩阵
    Eigen::Matrix3f skewSymmetric(const Eigen::Vector3f &v);

    // --- 名义状态量 (Nominal States) ---
    Eigen::Vector3f position;    // 位置 (n系)
    Eigen::Vector3f velocity;    // 速度 (n系)
    Eigen::Quaternionf attitude; // 姿态 (b系到n系的旋转)
    Eigen::Vector3f bg;          // 陀螺仪零偏
    Eigen::Vector3f ba;          // 加速度计零偏

    // --- 误差状态协方差与噪声矩阵 ---
    static Eigen::Matrix<float, 15, 15> P_cov; // 协方差矩阵 (分配到 DTCM)
    Eigen::Matrix<float, 15, 15> Q;            // 系统过程噪声协方差
    Eigen::Matrix<float, 6, 6> R;              // GNSS 量测噪声协方差

    // --- 系统常量 ---
    const float dt = 0.005f;                   // 200Hz 采样周期 (5ms)
    const Eigen::Vector3f gravity{0.0f, 0.0f, 9.81f}; // ENU坐标系下的重力矢量
};

#endif // __cplusplus

#endif /* FUSION_TASK_HPP */