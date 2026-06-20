#ifndef __LCD_TASK_H
#define __LCD_TASK_H

#include <stdint.h>
#include "cmsis_os.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 导航显示数据 — FusionTask → LcdTask 单向传递                                 */
/* ========================================================================== */
typedef struct {
    float    roll, pitch, yaw;        // deg
    double   latitude, longitude;     // deg
    float    altitude;                // m
    float    ve, vn, vu;              // m/s NEU
    float    std_att;                 // 姿态标准差 (deg)
    float    std_pos;                 // 位置标准差 (m)
    uint32_t gps_valid;               // 0=无GPS, 1=有效
    uint32_t imu_rate;                // IMU 数据率 (Hz)
    uint32_t pps_count;               // GPS 报文计数
} NavDisplayData_t;

extern NavDisplayData_t g_nav_display;
extern osSemaphoreId_t  LcdSemHandleHandle;

#ifdef __cplusplus
}
#endif

#endif /* __LCD_TASK_H */
