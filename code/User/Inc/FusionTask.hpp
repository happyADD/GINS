#ifndef FUSION_TASK_HPP
#define FUSION_TASK_HPP

#include "cmsis_os.h"
#include "queue.h"
#include "LcdDriver.h"

#ifdef __cplusplus
extern "C" {
#endif

void StartFusionTask(void *argument);

extern QueueHandle_t imuDataQueueHandle;
extern QueueHandle_t GNSSDataQueueHandle;

#ifdef __cplusplus
}
#endif

#endif
