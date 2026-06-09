#include "LcdDriver.h"
#include "task.h"
#include "cmsis_os.h"
#include "spi.h"
#include "stm32h7xx_hal_spi.h"
#include <string.h>

// ============================================================================
// 全局共享数据（导航任务 → LCD 任务单向写入）
// ============================================================================
NavDisplayData_t g_nav_display = {0};
extern osSemaphoreId_t LcdSemHandleHandle;

// ============================================================================
// 帧缓冲（AXI SRAM，通过 SCB_CleanDCache 保证 DMA 一致性）
// ============================================================================
static uint8_t g_frame_buffer[LCD_FRAME_BYTES];
static LcdHandle_t g_lcd;

// ============================================================================
// HUD 渲染：将导航数据绘制到帧缓冲
// ============================================================================
static void RenderNavDisplay(uint8_t* fb, const NavDisplayData_t* d) {
    uint16_t w = LCD_FRAME_W;
    uint16_t h = LCD_FRAME_H;

    // 清屏
    memset(fb, 0, LCD_FRAME_BYTES);

    //            标题栏
    FB_FillRect(fb, w, h, 0, 0, w, 28, LCD_COLOR_BLUE);
    FB_DrawString(fb, w, h, 4, 4, "GNSS-IMU Navigator", LCD_COLOR_WHITE, LCD_COLOR_BLUE, 16);

    uint16_t y = 36;

    //           姿态行
    FB_DrawStringF(fb, w, h, 4, y, LCD_COLOR_GREEN, LCD_COLOR_BLACK, 16,
                   "Roll:%+6.1f Pitch:%+6.1f", d->roll, d->pitch);
    y += 20;

    FB_DrawStringF(fb, w, h, 4, y, LCD_COLOR_GREEN, LCD_COLOR_BLACK, 16,
                   "Yaw :%+7.1f deg", d->yaw);
    y += 24;

    //           分隔线
    FB_FillRect(fb, w, h, 0, y, w, 2, LCD_COLOR_GRAY);
    y += 6;

    //           位置行
    FB_DrawStringF(fb, w, h, 4, y, LCD_COLOR_CYAN, LCD_COLOR_BLACK, 16,
                   "Lat: %.7f", d->latitude);
    y += 20;

    FB_DrawStringF(fb, w, h, 4, y, LCD_COLOR_CYAN, LCD_COLOR_BLACK, 16,
                   "Lon: %.7f", d->longitude);
    y += 20;

    FB_DrawStringF(fb, w, h, 4, y, LCD_COLOR_CYAN, LCD_COLOR_BLACK, 16,
                   "Alt: %.1f m", d->altitude);
    y += 24;

    //           速度行
    FB_FillRect(fb, w, h, 0, y, w, 2, LCD_COLOR_GRAY);
    y += 6;

    FB_DrawStringF(fb, w, h, 4, y, LCD_COLOR_YELLOW, LCD_COLOR_BLACK, 16,
                   "Ve:%+6.1f Vn:%+6.1f m/s", d->ve, d->vn);
    y += 20;

    FB_DrawStringF(fb, w, h, 4, y, LCD_COLOR_YELLOW, LCD_COLOR_BLACK, 16,
                   "Vu: %+6.1f m/s", d->vu);
    y += 24;

    //           状态栏
    FB_FillRect(fb, w, h, 0, h - 60, w, 2, LCD_COLOR_GRAY);

    // GPS 状态指示
    uint16_t gps_color = d->gps_valid ? LCD_COLOR_GREEN : LCD_COLOR_RED;
    FB_DrawStringF(fb, w, h, 4, h - 52, gps_color, LCD_COLOR_BLACK, 16,
                   "GPS:%s", d->gps_valid ? " OK" : "NO ");
    FB_FillRect(fb, w, h, 60, h - 48, 24, 24, gps_color);
    // GPS 统计
    FB_DrawStringF(fb, w, h, 90, h - 52, LCD_COLOR_GRAY, LCD_COLOR_BLACK, 16,
                   "PPS:%u Rate:%uHz", (unsigned)d->pps_count, (unsigned)d->imu_rate);

    //           标准差（底部）
    FB_DrawStringF(fb, w, h, 4, h - 24, LCD_COLOR_GRAY, LCD_COLOR_BLACK, 16,
                   "StdAtt:%.4f StdPos:%.4f", d->std_att, d->std_pos);
}

// ============================================================================
// LCD 屏显任务入口（最低优先级，由 freertos.c 的 __weak 声明覆盖）
// ============================================================================
void StartLCDTask(void* argument) {
    (void)argument;

    // 等待 SPI5 + FreeRTOS 外围就绪
    osDelay(100);

    // 绑定 GPIO 引脚（CS 由 SPI 硬件 NSS 管理，无需软件控制）
    g_lcd.hspi     = &hspi5;
    g_lcd.dc_port  = LCD_DC_GPIO_Port;
    g_lcd.dc_pin   = LCD_DC_Pin;
    g_lcd.res_port = NULL;
    g_lcd.res_pin  = 0;

    // 初始化屏幕硬件
    LCD_Init(&g_lcd, &hspi5);
    LCD_SetDirection(&g_lcd, LCD_DIR_HORIZONTAL);
    LCD_Clear(&g_lcd, LCD_COLOR_BLACK);

    // 背光开启（BL 引脚）
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);

    // 首帧：绘制启动画面
    memset(g_frame_buffer, 0, LCD_FRAME_BYTES);
    FB_DrawString(g_frame_buffer, LCD_FRAME_W, LCD_FRAME_H,
                  30, 110, "GNSS-IMU", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 24);
    FB_DrawString(g_frame_buffer, LCD_FRAME_W, LCD_FRAME_H,
                  30, 140, "Booting...", LCD_COLOR_GRAY, LCD_COLOR_BLACK, 16);
    LCD_UpdateFrameAsync(&g_lcd, g_frame_buffer);

    for (;;) {
        // 等待导航任务发出的刷新信号量（阻塞直到被唤醒）
        osSemaphoreAcquire(LcdSemHandleHandle, osWaitForever);

        // 若上一次 DMA 传输仍未完成，丢弃本次请求（丢帧策略）
        if (g_lcd.is_busy) {
            continue;
        }

        // 将导航数据渲染到帧缓冲
        RenderNavDisplay(g_frame_buffer, &g_nav_display);

        // 非阻塞 DMA 全屏刷新
        LCD_UpdateFrameAsync(&g_lcd, g_frame_buffer);
    }
}

// ============================================================================
// HAL SPI TX Complete 回调接管
// ※ 此回调会覆盖 HAL 的 __weak 默认实现，无需在 stm32h7xx_it.c 中额外处理
// ============================================================================
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi) {
    if (hspi->Instance == hspi5.Instance) {
        LCD_DMA_TxCpltCallback(hspi);
    }
}
