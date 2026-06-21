#include "LcdDriver.h"
#include "LcdTask.h"
#include "task.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>

/* ========================================================================== */
/* 共享数据(LcdSemHandleHandle 声明来自 LcdTask.h)                               */
/* ========================================================================== */
NavDisplayData_t g_nav_display;
osSemaphoreId_t LcdSemHandleHandle = NULL;

/* ========================================================================== */
/* HUD 布局常量                                                                */
/* ========================================================================== */
#define VX_ROLL      80
#define VX_POS       60
#define VX_VN        156
#define VX_VAL2      44

/* ========================================================================== */
/* 静态框架 — 绘制一次后不再变化                                                */
/* ========================================================================== */
static void DrawStaticFrame(void) {
    uint16_t y;

    LCD_Clear(COLOR_BLACK);

    /* 标题栏 */
    LCD_FillArea(0, 0, LCD_WIDTH - 1, 38, COLOR_BLUE);
    LCD_ShowString(8, 10, "GNSS-IMU Navigator", COLOR_WHITE, COLOR_BLUE, 24);

    /* 姿态标签 */
    y = 48;
    LCD_ShowString(8, y,     "Roll:",  COLOR_WHITE, COLOR_BLACK, 24);
    y += 28;
    LCD_ShowString(8, y,     "Pitch:", COLOR_WHITE, COLOR_BLACK, 24);
    y += 28;
    LCD_ShowString(8, y,     "Yaw:",   COLOR_WHITE, COLOR_BLACK, 24);
    y += 28;
    LCD_FillArea(0, y, LCD_WIDTH - 1, y + 2, COLOR_GRAY);
    y += 10;

    /* 位置标签 */
    LCD_ShowString(8, y,      "Lat:", COLOR_WHITE, COLOR_BLACK, 20);
    y += 24;
    LCD_ShowString(8, y,      "Lon:", COLOR_WHITE, COLOR_BLACK, 20);
    y += 24;
    LCD_ShowString(8, y,      "Alt:", COLOR_WHITE, COLOR_BLACK, 20);
    y += 24;
    LCD_FillArea(0, y, LCD_WIDTH - 1, y + 2, COLOR_GRAY);
    y += 10;

    /* 速度标签 */
    LCD_ShowString(8,   y,      "Ve:", COLOR_WHITE, COLOR_BLACK, 20);
    LCD_ShowString(120, y,      "Vn:", COLOR_WHITE, COLOR_BLACK, 20);
    LCD_ShowString(8,   y + 24, "Vu:", COLOR_WHITE, COLOR_BLACK, 20);

    /* 底部状态栏分隔线 */
    LCD_FillArea(0, LCD_HEIGHT - 45, LCD_WIDTH - 1, LCD_HEIGHT - 43, COLOR_GRAY);
}

/* ========================================================================== */
/* 动态 HUD 更新 — 擦除旧值 + 写新值（全帧缓冲操作）                              */
/* ========================================================================== */
static void UpdateHUD(const NavDisplayData_t *d) {
    char buf[64];

    /* 姿态 */
    snprintf(buf, sizeof(buf), "%+8.4f", d->roll);
    LCD_FillArea(VX_ROLL, 48, VX_ROLL + 139, 48 + 23, COLOR_BLACK);
    LCD_ShowString(VX_ROLL, 48, buf, COLOR_GREEN, COLOR_BLACK, 24);

    snprintf(buf, sizeof(buf), "%+8.4f", d->pitch);
    LCD_FillArea(VX_ROLL, 76, VX_ROLL + 139, 76 + 23, COLOR_BLACK);
    LCD_ShowString(VX_ROLL, 76, buf, COLOR_GREEN, COLOR_BLACK, 24);

    snprintf(buf, sizeof(buf), "%8.4f", d->yaw);
    LCD_FillArea(VX_ROLL, 104, VX_ROLL + 139, 104 + 23, COLOR_BLACK);
    LCD_ShowString(VX_ROLL, 104, buf, COLOR_GREEN, COLOR_BLACK, 24);

    /* 位置 */
    snprintf(buf, sizeof(buf), "%.7f", d->latitude);
    LCD_FillArea(VX_POS, 142, VX_POS + 139, 142 + 19, COLOR_BLACK);
    LCD_ShowString(VX_POS, 142, buf, COLOR_CYAN, COLOR_BLACK, 20);

    snprintf(buf, sizeof(buf), "%.7f", d->longitude);
    LCD_FillArea(VX_POS, 166, VX_POS + 139, 166 + 19, COLOR_BLACK);
    LCD_ShowString(VX_POS, 166, buf, COLOR_CYAN, COLOR_BLACK, 20);

    snprintf(buf, sizeof(buf), "%.1f m", d->altitude);
    LCD_FillArea(VX_POS, 190, VX_POS + 139, 190 + 19, COLOR_BLACK);
    LCD_ShowString(VX_POS, 190, buf, COLOR_CYAN, COLOR_BLACK, 20);

    /* 速度 */
    snprintf(buf, sizeof(buf), "%+6.3f", d->ve);
    LCD_FillArea(VX_VAL2, 220, VX_VAL2 + 45, 220 + 19, COLOR_BLACK);
    LCD_ShowString(VX_VAL2, 220, buf, COLOR_YELLOW, COLOR_BLACK, 20);

    snprintf(buf, sizeof(buf), "%+6.3f", d->vn);
    LCD_FillArea(VX_VN, 220, VX_VN + 95, 220 + 19, COLOR_BLACK);
    LCD_ShowString(VX_VN, 220, buf, COLOR_YELLOW, COLOR_BLACK, 20);

    snprintf(buf, sizeof(buf), "%+6.3f", d->vu);
    LCD_FillArea(VX_VAL2, 244, VX_VAL2 + 95, 244 + 19, COLOR_BLACK);
    LCD_ShowString(VX_VAL2, 244, buf, COLOR_YELLOW, COLOR_BLACK, 20);

    /* 状态栏 */
    LCD_FillArea(0, LCD_HEIGHT - 44, LCD_WIDTH - 1, LCD_HEIGHT - 1, COLOR_BLACK);
    snprintf(buf, sizeof(buf), "GPS:%s  IMU:%luHz  PPS:%lu",
             d->gps_valid ? "OK" : "NO",
             (unsigned long)d->imu_rate, (unsigned long)d->pps_count);
    LCD_ShowString(8, LCD_HEIGHT - 36, buf,
                   d->gps_valid ? COLOR_GREEN : COLOR_RED, COLOR_BLACK, 16);
    snprintf(buf, sizeof(buf), "StdAtt:%.4f  StdPos:%.4f", d->std_att, d->std_pos);
    LCD_ShowString(8, LCD_HEIGHT - 16, buf, COLOR_GRAY, COLOR_BLACK, 16);
}

/* ========================================================================== */
/* HAL SPI TX 完成回调 — 转发至驱动层                                            */
/* ========================================================================== */
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI5) {
        LCD_DMA_TxCpltCallback();
    }
}

/* ========================================================================== */
/* LCD 任务入口                                                                 */
/* ========================================================================== */
void StartLCDTask(void *argument) {
    (void)argument;

    printf("[LCD] Task started\n");

    /* 强制 PH6 输出 HIGH — 绕过 HAL，直接寄存器写入验证 GPIOH 硬件 */
    GPIOH->BSRR = GPIO_PIN_6;

    /* 读回 RCC + GPIOH 全部寄存器诊断冷启动硬件状态 */
    printf("[LCD] AHB4ENR=0x%08lx AHB4RSTR=0x%08lx\n",
           RCC->AHB4ENR, RCC->AHB4RSTR);
    printf("[LCD] MODER=0x%08lx OTYPER=0x%08lx OSPEEDR=0x%08lx PUPDR=0x%08lx ODR=0x%08lx\n",
           GPIOH->MODER, GPIOH->OTYPER, GPIOH->OSPEEDR, GPIOH->PUPDR, GPIOH->ODR);

    /* 注册任务句柄（供 ISR 通知使用） */
    LCD_RegisterTask(xTaskGetCurrentTaskHandle());

    /* 诊断 P1: 慢闪 2 次 = 任务已启动 */
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_RESET);
    osDelay(200);
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);
    osDelay(200);
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_RESET);
    osDelay(200);
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);
    osDelay(200);
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_RESET);

    /* ============ 阶段 1: 初始化序列 ============ */

    /* [1] 等待 ST7789 上电稳定 */
    osDelay(PWRON_DELAY_MS);

    bool init_ok = true;

    /* [2] 执行 ST7789 初始化 */
    LCD_Status_t init_result = LCD_Init();
    if (init_result != LCD_STATUS_OK) {
        printf("[LCD] Init FAILED: %s\n", LCD_GetErrorString());
        init_ok = false;
        /* 诊断 P2a: 长灭 800ms = LCD_Init 失败 */
        HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_RESET);
        osDelay(800);
        HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);
    } else {
        /* 诊断 P2b: 快闪 3 次 = LCD_Init 成功 */
        for (int k = 0; k < 3; ++k) {
            HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_RESET);
            osDelay(100);
            HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);
            osDelay(100);
        }
        HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_RESET);
    }

    /* [3] 链路验证: 全红帧 → DMA（诊断用，确认 SPI 数据到达 ST7789） */
    if (init_ok) {
        LCD_Clear(COLOR_RED);
        if (LCD_FlushFrameBuffer() != LCD_STATUS_OK) {
            printf("[LCD] Probe DMA failed\n");
            init_ok = false;
        } else {
            /* 诊断 P3: 灭 500ms 再亮 = probe 帧发送成功 */
            HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_RESET);
            osDelay(500);
            HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);
        }
    }

    /* [4] 绘制静态框架 → DMA */
    if (init_ok) {
        memset(g_lcd_fb, 0x00, sizeof(g_lcd_fb));
        DrawStaticFrame();
        if (LCD_FlushFrameBuffer() != LCD_STATUS_OK) {
            printf("[LCD] Static frame DMA failed\n");
            init_ok = false;
        }
    }

    if (!init_ok) {
        /* 诊断 P4: 快闪 5 次 = 进入了失败分支 */
        for (int k = 0; k < 5; ++k) {
            HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);
            osDelay(100);
            HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_RESET);
            osDelay(100);
        }
        printf("[LCD] Init sequence failed. Task suspended.\n");
        vTaskSuspend(NULL);
    }

    /* [5] 背光最后打开 — 用户看不到任何花屏/闪屏 */
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);

    /* ============ 阶段 2: 动态 HUD 刷新循环 ============ */

    for (;;) {
        /* 阻塞等待 FusionTask 释放信号量 */
        osSemaphoreAcquire(LcdSemHandleHandle, osWaitForever);

        /* 内存屏障 — 确保读到 FusionTask 写入的最新 g_nav_display 值 */
        __DMB();

        /* 状态门控：硬件错误跳过渲染，WARN/OK 允许 */
        if (LCD_GetState() == LCD_ERR_HW) {
            continue;
        }

        /* 渲染到帧缓冲（纯 RAM 操作，不触发 SPI） */
        UpdateHUD(&g_nav_display);

        /* 唯一 SPI DMA 入口 — 将帧缓冲发送到 ST7789 */
        if (LCD_FlushFrameBuffer() != LCD_STATUS_OK) {
            printf("[LCD] Flush DMA error\n");
        }

        /* 等待 DMA 完成通知（可选，当前使用阻塞 SPI 无需等待） */
    }
}
