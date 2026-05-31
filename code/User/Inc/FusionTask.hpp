#ifndef FUSION_TASK_HPP
#define FUSION_TASK_HPP

#include "cmsis_os.h" // 包含 RTOS API
#include "UniTypedef.h" 
/* C 与 C++ 的桥接声明 */
#ifdef __cplusplus
extern "C" {
#endif

// 这是留给 freertos.c 调用的入口函数
void FusionTask_CPP_Main(void *argument);

#ifdef __cplusplus
}
#endif

/* 纯 C++ 的声明放在外部，C 编译器看不到这部分 */
#ifdef __cplusplus
#include <Eigen/Dense>

class FusionEngine {
public:
    FusionEngine();
    void Predict(const ImuMsg_t& imu);
    void Update(const GnssFix_t& gnss);
private:
    // 将大矩阵分配到 DTCM RAM 加速（利用之前提到的优化）
    static Eigen::Matrix<float, 15, 15> P_cov;
    Eigen::Vector3f position;
};

#endif // __cplusplus

#endif /* FUSION_TASK_HPP */