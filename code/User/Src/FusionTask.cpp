#include "FusionTask.hpp"

// ---------------------------------------------------------
// 静态大矩阵内存分配 (STM32 性能优化)
// 将 15x15 的协方差矩阵分配到内部紧耦合内存 (DTCM RAM)
// ---------------------------------------------------------
__attribute__((section(".dtcmram"))) Eigen::Matrix<float, 15, 15> FusionEngine::P_cov;

// ---------------------------------------------------------
// C++ 类实现
// ---------------------------------------------------------

FusionEngine::FusionEngine()
{
    // 1. 初始化名义状态
    position.setZero();
    velocity.setZero();
    attitude.setIdentity(); // 四元数初始化为 [w=1, x=0, y=0, z=0]
    bg.setZero();
    ba.setZero();

    // 2. 初始化误差状态协方差矩阵 P
    P_cov.setIdentity();
    P_cov.block<3, 3>(0, 0) *= 1.0f;    // 位置误差初始方差
    P_cov.block<3, 3>(3, 3) *= 1.0f;    // 速度误差初始方差
    P_cov.block<3, 3>(6, 6) *= 0.1f;    // 姿态误差初始方差 (rad^2)
    P_cov.block<3, 3>(9, 9) *= 0.01f;   // 陀螺仪零偏初始方差
    P_cov.block<3, 3>(12, 12) *= 0.01f; // 加速度计零偏初始方差

    // 3. 初始化过程噪声 Q 和量测噪声 R (需根据具体传感器标定参数调整)
    Q.setIdentity();
    Q *= 1e-4f; 
    
    R.setIdentity();
    R.block<3, 3>(0, 0) *= 0.5f; // GNSS 位置噪声
    R.block<3, 3>(3, 3) *= 0.1f; // GNSS 速度噪声
}

// 辅助函数：构造反对称矩阵
Eigen::Matrix3f FusionEngine::skewSymmetric(const Eigen::Vector3f &v) {
    Eigen::Matrix3f skew;
    skew <<  0,    -v.z(),  v.y(),
             v.z(),  0,    -v.x(),
            -v.y(),  v.x(),  0;
    return skew;
}

void FusionEngine::Predict(const ImuMsg_t &imu)
{
    // --- 1. 获取并补偿当前的 IMU 测量值 ---
    Eigen::Vector3f w_b = Eigen::Vector3f(imu.gx, imu.gy, imu.gz) - bg;
    Eigen::Vector3f f_b = Eigen::Vector3f(imu.ax, imu.ay, imu.az) - ba;

    // --- 2. 名义状态运动学积分 (Nominal State Kinematics) ---
    // 2.1 姿态更新 (四元数一阶龙格库塔积分)
    Eigen::Quaternionf dq;
    dq.w() = 1.0f;
    dq.vec() = 0.5f * w_b * dt;
    attitude = (attitude * dq).normalized(); // 必须归一化以防止数值发散
    
    Eigen::Matrix3f C_b_n = attitude.toRotationMatrix();

    // 2.2 速度和位置更新 (忽略地球自转牵连速度的简化版)
    Eigen::Vector3f a_n = C_b_n * f_b - gravity;
    position += velocity * dt + 0.5f * a_n * dt * dt;
    velocity += a_n * dt;

    // --- 3. 误差状态协方差更新 (Error State Covariance) ---
    // 构建连续时间状态转移雅可比矩阵的离散化形式 Phi = I + F*dt
    Eigen::Matrix<float, 15, 15> Phi = Eigen::Matrix<float, 15, 15>::Identity();
    Phi.block<3, 3>(0, 3) = Eigen::Matrix3f::Identity() * dt;
    Phi.block<3, 3>(3, 6) = -skewSymmetric(C_b_n * f_b) * dt;
    Phi.block<3, 3>(3, 12) = -C_b_n * dt;
    Phi.block<3, 3>(6, 9)  = -C_b_n * dt;

    // 传播协方差: P = Phi * P * Phi^T + Q
    P_cov = Phi * P_cov * Phi.transpose() + Q * dt;
}

void FusionEngine::Update(const GnssFix_t &gnss)
{
    // 如果没有有效定位，则跳过更新
    if (gnss.fixType == 0) return; 

    // --- 1. 构建量测残差 z = Nominal - GNSS_Measurement ---
    Eigen::Vector<float, 6> z;
    z.head<3>() = position - Eigen::Vector3f(gnss.x, gnss.y, gnss.z);
    z.tail<3>() = velocity - Eigen::Vector3f(gnss.vx, gnss.vy, gnss.vz);

    // --- 2. 构建观测矩阵 H ---
    Eigen::Matrix<float, 6, 15> H = Eigen::Matrix<float, 6, 15>::Zero();
    H.block<3, 3>(0, 0) = Eigen::Matrix3f::Identity(); // 对应位置观测
    H.block<3, 3>(3, 3) = Eigen::Matrix3f::Identity(); // 对应速度观测

    // --- 3. 计算卡尔曼增益 K ---
    // S = H * P * H^T + R
    Eigen::Matrix<float, 6, 6> S = H * P_cov * H.transpose() + R;
    // K = P * H^T * S^-1
    Eigen::Matrix<float, 15, 6> K = P_cov * H.transpose() * S.inverse();

    // --- 4. 计算后验误差状态 ---
    Eigen::Vector<float, 15> delta_x = K * z;

    // --- 5. 更新协方差矩阵 P = (I - K * H) * P ---
    Eigen::Matrix<float, 15, 15> I = Eigen::Matrix<float, 15, 15>::Identity();
    P_cov = (I - K * H) * P_cov;
    
    // 强制对称，防止长时间运行后因浮点误差导致非正定矩阵发散
    P_cov = 0.5f * (P_cov + P_cov.transpose());

    // --- 6. 误差状态反馈到名义状态 (Feedback) ---
    position -= delta_x.segment<3>(0);
    velocity -= delta_x.segment<3>(3);
    
    // 姿态误差补偿 (失准角转换为四元数补偿)
    Eigen::Vector3f dtheta = delta_x.segment<3>(6);
    Eigen::Quaternionf dq_err;
    dq_err.w() = 1.0f;
    dq_err.vec() = -0.5f * dtheta;
    attitude = (attitude * dq_err).normalized();

    // 零偏补偿
    bg -= delta_x.segment<3>(9);
    ba -= delta_x.segment<3>(12);

    // delta_x 是局部变量，在此作用域结束后自动销毁，等效于隐式完成了误差状态清零 (Reset)
}

// ---------------------------------------------------------
// FreeRTOS 任务入口 (C 环境调用)
// ---------------------------------------------------------
void StartFusionTask(void *argument)
{
    // 利用任务独立堆栈实例化类，确保线程安全且不增加全局内存开销
    FusionEngine KF;
    
    uint32_t PreviousWakeTime = osKernelGetTickCount();
    const uint32_t TimeIncrement = 5; // 系统滴答，假设 1tick=1ms，则为 5ms (200Hz)
    
    ImuMsg_t thisImu;
    GnssFix_t thisGnss;

    while (1)
    {
        // 绝对延时，保证严格的 200Hz 周期解算
        // 注意：新版 CMSIS_OS2 可能需要传递指针：osDelayUntil(&PreviousWakeTime, TimeIncrement);
        osDelayUntil(PreviousWakeTime + TimeIncrement);
        PreviousWakeTime += TimeIncrement;
        
        // 1. 获取高频 IMU 数据
        if (xQueueReceive(imuDataQueueHandle, &thisImu, 0) == pdTRUE) 
        {
            // 执行预测步骤推进系统状态
            KF.Predict(thisImu);
        }

        // 2. 获取低频 GNSS 数据 (非阻塞)
        if (xQueueReceive(GNSSDataQueueHandle, &thisGnss, 0) == pdTRUE) 
        {
            // 只有 GNSS 产生新数据时，才触发量测更新修正累积误差
            KF.Update(thisGnss);
        }
    }
}