#include "FusionTask.hpp"

FusionEngine::FusionEngine()
{
    P_cov.setIdentity();
    position.setZero();
}

// 将大矩阵分配到 DTCM RAM 加速（利用之前提到的优化）
__attribute__((section(".dtcmram"))) Eigen::Matrix<float, 15, 15> FusionEngine::P_cov;

void FusionEngine::Predict(const ImuMsg_t &imu)
{
    // 你的 EKF 预测逻辑
}

// ---------------------------------------------------------
// 核心桥接函数实现：将控制权从 C 移交到 C++
// ---------------------------------------------------------
extern "C" void StartFusionTask(void *argument)
{
    // 注意：不要在全局区实例化大对象，在这实例化可以利用任务的独立堆栈
    FusionEngine KF;
    uint32_t PreviousWakeTime = osKernelGetTickCount();
    const uint32_t TimeIncrement = 5; // 200Hz

    while (1)
    {
        osDelayUntil(PreviousWakeTime + TimeIncrement);
        PreviousWakeTime += TimeIncrement;
        ImuMsg_t thisImu;
        xQueueReceive(imuDataQueueHandle, &thisImu, 0);
        GnssData_t thisGnss;
        xQueueReceive(GNSSDataQueueHandle, &thisGnss, 0);

        KF.Predict(thisImu);
        KF.Update(thisGnss);
    }
}