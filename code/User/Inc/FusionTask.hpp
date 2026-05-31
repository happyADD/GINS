#ifndef FUSION_TASK_HPP
#define FUSION_TASK_HPP

#include "cmsis_os.h"
#include "UniTypedef.h"
#include "task.h"
#include "queue.h"

#ifdef __cplusplus
extern "C"
{
#endif

void StartFusionTask(void *argument);
extern QueueHandle_t imuDataQueueHandle;
extern QueueHandle_t GNSSDataQueueHandle;

#ifdef __cplusplus
}
#endif

/* 纯 C++ 的声明放在外部，C 编译器看不到这部分 */
#ifdef __cplusplus
#include <Eigen/Dense>

class FusionEngine
{
public:
    FusionEngine();
    void Predict(const ImuMsg_t &imu);
    void Update(const GnssFix_t &gnss);

private:
    static Eigen::Matrix<float, 15, 15> P_cov;
    Eigen::Vector3f position;
};

#endif // __cplusplus

#endif /* FUSION_TASK_HPP */