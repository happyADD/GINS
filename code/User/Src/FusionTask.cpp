#include "FusionTask.hpp"
#include "usart.h" // 如果需要底层外设

// 类的具体实现
FusionEngine::FusionEngine() {
    P_cov.setIdentity();
    position.setZero();
}

// 定义类静态成员，放在文件作用域（不能在函数内定义）
__attribute__((section(".dtcmram"))) Eigen::Matrix<float,15,15> FusionEngine::P_cov;

void FusionEngine::Predict(const ImuMsg_t& imu) {
    // 你的 EKF 预测逻辑
}

// ---------------------------------------------------------
// 核心桥接函数实现：将控制权从 C 移交到 C++
// ---------------------------------------------------------
extern "C" void FusionTask_CPP_Main(void *argument) {
    // 1. 实例化你的 C++ 核心类
    // 注意：不要在全局区实例化大对象，在这实例化可以利用任务的独立堆栈
    
    FusionEngine engine;
    
    ImuMsg_t currentImu;
    
    // 2. 建立绝对节拍
    uint32_t PreviousWakeTime = osKernelGetTickCount();
    const uint32_t TimeIncrement = 5; // 200Hz

    // 3. 进入传统的 RTOS 死循环
    for(;;) {
        osDelayUntil(PreviousWakeTime + TimeIncrement);
        PreviousWakeTime += TimeIncrement;

        // 假设 imuDataQueueHandle 是在 freertos.c 中全局声明的 extern 变量
        extern osMessageQueueId_t imuDataQueueHandle;
        
        while (osMessageQueueGet(imuDataQueueHandle, &currentImu, NULL, 0) == osOK) {
            engine.Predict(currentImu);
        }
        
        // 发布全局状态快照...
    }
}