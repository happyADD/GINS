#include "FusionTask.hpp"
#include "NavAdapter.h"
#include "nav_engine.hpp"
#include "task.h"

static NavigationEngine g_nav;

void StartFusionTask(void *argument)
{
    (void)argument;
    osDelay(200);  // 等待传感器启动

    g_nav.Initialize(31.4140, 121.4730, 15.0,    // lat, lon, alt
                      0.0, 0.0, 0.0);              // roll, pitch, yaw（粗对准未实现，用零值）

    ImuMsg_t   imuBuf;
    GnssData_t gnssBuf;
    uint32_t   lcdTick = 0, ppsCnt = 0;

    for (;;) {
        while (xQueueReceive(imuDataQueueHandle, &imuBuf, 0) == pdPASS) {
            ImuSample s;
            ImuToSample(imuBuf, s);
            g_nav.ProcessImu(0.01, s.gyro, s.accel);
        }

        if (xQueueReceive(GNSSDataQueueHandle, &gnssBuf, 0) == pdPASS) {
            GpsMeasurement g;
            GnssToGps(gnssBuf, g);
            g_nav.ProcessGps(g);
            ppsCnt++;
            g_nav_display.gps_valid = 1;
        }

        if (++lcdTick >= 80) {
            lcdTick = 0;
            g_nav_display.roll      = (float)g_nav.roll();
            g_nav_display.pitch     = (float)g_nav.pitch();
            g_nav_display.yaw       = (float)g_nav.yaw();
            g_nav_display.latitude  = g_nav.latitude();
            g_nav_display.longitude = g_nav.longitude();
            g_nav_display.altitude  = (float)g_nav.altitude();
            auto vel = g_nav.velocity();
            g_nav_display.ve = (float)vel(0);
            g_nav_display.vn = (float)vel(1);
            g_nav_display.vu = (float)vel(2);
            g_nav_display.std_att  = (float)g_nav.std_att_deg();
            g_nav_display.std_pos  = (float)g_nav.std_pos_m();
            g_nav_display.imu_rate = 100;
            g_nav_display.pps_count = ppsCnt;
            osSemaphoreRelease(LcdSemHandleHandle);
        }

        // 2. 处理 GPS 队列（~2 Hz）
        if (xQueueReceive(GNSSDataQueueHandle, &gnssBuf, 0) == pdPASS) {
            GpsMeasurement g;
            GnssToGps(gnssBuf, g);
            g_nav.ProcessGps(g);
        }

        // 3. LCD 输出（每 400ms = 约 2.5 Hz）
        if (++lcdTick >= 80) {
            lcdTick = 0;
            g_nav_display.roll      = (float)g_nav.roll();
            g_nav_display.pitch     = (float)g_nav.pitch();
            g_nav_display.yaw       = (float)g_nav.yaw();
            g_nav_display.latitude  = g_nav.latitude();
            g_nav_display.longitude = g_nav.longitude();
            g_nav_display.altitude  = (float)g_nav.altitude();
            auto vel = g_nav.velocity();
            g_nav_display.ve = (float)vel(0);
            g_nav_display.vn = (float)vel(1);
            g_nav_display.vu = (float)vel(2);
            g_nav_display.std_att = (float)g_nav.std_att_deg();
            g_nav_display.std_pos = (float)g_nav.std_pos_m();
            g_nav_display.imu_rate = 100;
            g_nav_display.pps_count = ppsCnt;
            osSemaphoreRelease(LcdSemHandleHandle);
        }

        osDelay(5);  // 200 Hz 轮询
    }
}
