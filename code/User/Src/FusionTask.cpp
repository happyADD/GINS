#include "FusionTask.hpp"
#include "NavAdapter.h"
#include "nav_engine.hpp"
#include "task.h"
#include "cmsis_compiler.h"
#include <cmath>

/* 静态存储 + placement new — 防止全局初始化在 FPU/时钟就绪前执行 */
alignas(NavigationEngine) static uint8_t g_nav_storage[sizeof(NavigationEngine)];
#define g_nav (*reinterpret_cast<NavigationEngine*>(g_nav_storage))

void StartFusionTask(void *argument)
{
    (void)argument;

    /* ── 静态加速度调平（粗对准）──
       采集 15 秒加速度数据（10Hz = 150 样本），用平均重力矢量估计初始横滚/俯仰。
       航向无法从加速度计确定，设为 0。 */
    {
        Vector3d accel_sum = Vector3d::Zero();
        uint32_t  sample_cnt = 0;
        TickType_t t0 = osKernelGetTickCount();
        constexpr TickType_t ALIGN_DURATION_MS = 5000;
        constexpr TickType_t ALIGN_PERIOD_MS   = 10;

        while ((osKernelGetTickCount() - t0) < ALIGN_DURATION_MS) {
            ImuMsg_t imuBuf;
            if (xQueueReceive(imuDataQueueHandle, &imuBuf, 0) == pdPASS) {
                ImuSample s;
                ImuToSample(imuBuf, s);
                accel_sum += s.accel;
                sample_cnt++;
            }
            osDelay(ALIGN_PERIOD_MS);
        }

        double roll_init = 0.0, pitch_init = 0.0, yaw_init = 0.0;
        if (sample_cnt > 0) {
            Vector3d accel_avg = accel_sum / (double)sample_cnt;
            // 横滚（绕 Forward/Y 轴）：atan2(Right, Up)
            roll_init  = std::atan2(accel_avg(1), accel_avg(2)) * constants::kRadToDeg;
            // 俯仰（绕 Right/X 轴）：atan2(-Forward, sqrt(Right²+Up²))
            pitch_init = std::atan2(-accel_avg(0),
                std::sqrt(accel_avg(1)*accel_avg(1) + accel_avg(2)*accel_avg(2)))
                * constants::kRadToDeg;
        }

        FilterConfig cfg{};
        cfg.discrete_period = 0.1;  // 10 Hz IMU

        new (g_nav_storage) NavigationEngine;  // placement new — FPU/时钟已就绪
        g_nav.Initialize(31.4140, 121.4730, 15.0,
                         roll_init, pitch_init, yaw_init, cfg);
    }

    ImuMsg_t   imuBuf;
    GnssData_t gnssBuf;
    uint32_t   lcdTick = 0, ppsCnt = 0;
    uint8_t    imu_rate = 0;
    double     last_t = 0.0;
    bool       first_imu = true;

    /* ── 零速修正（ZUPT）──
       采集 5 秒 IMU 数据（10Hz = 50 样本），每步积分后做零速量测更新。
       修正对准残余速度误差和 IMU 初始漂移。σ=1e-4 m/s，K≈0.9997。 */
    {
        TickType_t t0 = osKernelGetTickCount();
        constexpr TickType_t ZUPT_DURATION_MS = 10;

        while ((osKernelGetTickCount() - t0) < ZUPT_DURATION_MS) {
            ImuMsg_t imuBuf;
            if (xQueueReceive(imuDataQueueHandle, &imuBuf, 0) == pdPASS) {
                ImuSample s;
                ImuToSample(imuBuf, s);
                double dt = (s.timestamp - last_t);
                if (dt <= 0.0 || dt > 0.5) dt = 0.1;
                last_t = s.timestamp;
                g_nav.ProcessImu(dt, s.gyro, s.accel, true);  // do_zupt
            }
            osDelay(10);
        }
        first_imu = true;
    }

    for (;;) {
        while (xQueueReceive(imuDataQueueHandle, &imuBuf, 0) == pdPASS) {
            ImuSample s;
            ImuToSample(imuBuf, s);
            /* 使用真实 IMU 时间戳（秒），防跳变夹持到 [0.001, 0.1] */
            double dt = first_imu ? 0.1 : (s.timestamp - last_t);
            if (dt <= 0.0 || dt > 0.5) dt = 0.1;
            last_t = s.timestamp;
            first_imu = false;
            imu_rate = (uint8_t)(1.0 / dt);
            g_nav.ProcessImu(dt, s.gyro, s.accel);
        }

        if (xQueueReceive(GNSSDataQueueHandle, &gnssBuf, 0) == pdPASS) {
						if(gnssBuf.N_S == 0x00 || gnssBuf.E_W == 0x00) continue;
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
            g_nav_display.imu_rate = imu_rate;
            g_nav_display.pps_count = ppsCnt;
            __DMB();
            osSemaphoreRelease(LcdSemHandleHandle);
        }

        osDelay(5);  // 200 Hz 轮询
    }
}
