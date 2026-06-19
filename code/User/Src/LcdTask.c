#include "LcdDriver.h"
#include "task.h"
#include "cmsis_os.h"
#include "spi.h"
#include <string.h>
#include <stdio.h>

NavDisplayData_t g_nav_display;
extern osSemaphoreId_t LcdSemHandleHandle;

static LcdHandle_t g_lcd;

#define VX_VAL    80
#define VX_VAL2   44
#define VX_VN_VAL 156
#define VAL_W     140   // 24pt "±123.4567" = 11ch × 12px = 132, 取 140
#define VAL_H     28

// 擦除旧值 + 写新值
static void DrawValue(uint16_t x, uint16_t y, const char* val, uint16_t color, uint8_t size)
{
    LCD_FillArea(&g_lcd, x, y, x + 50 - 1, y + 24 - 1, LCD_COLOR_BLACK);
    LCD_ShowString(&g_lcd, x, y, val, color, LCD_COLOR_BLACK, size);
}

// 静态框架 — 仅绘制一次
static void DrawStaticFrame(void)
{
    uint16_t w = g_lcd.width, h = g_lcd.height;
    uint16_t y;

    LCD_Clear(&g_lcd, LCD_COLOR_BLACK);
    LCD_FillArea(&g_lcd, 0, 0, w, 38, LCD_COLOR_BLUE);
    LCD_ShowString(&g_lcd, 8, 10, "GNSS-IMU Navigator", LCD_COLOR_WHITE, LCD_COLOR_BLUE, 24);

    y = 48;
    LCD_ShowString(&g_lcd, 8, y,   "Roll:",  LCD_COLOR_WHITE, LCD_COLOR_BLACK, 24);
    y += VAL_H;
    LCD_ShowString(&g_lcd, 8, y,   "Pitch:", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 24);
    y += VAL_H;
    LCD_ShowString(&g_lcd, 8, y,   "Yaw:",   LCD_COLOR_WHITE, LCD_COLOR_BLACK, 24);
    y += VAL_H;
    LCD_FillArea(&g_lcd, 0, y, w - 1, y + 2, LCD_COLOR_GRAY);
    y += 10;

    LCD_ShowString(&g_lcd, 8, y, "Lat:", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 20);
    y += 24;
    LCD_ShowString(&g_lcd, 8, y, "Lon:", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 20);
    y += 24;
    LCD_ShowString(&g_lcd, 8, y, "Alt:", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 20);
    y += 24;
    LCD_FillArea(&g_lcd, 0, y, w - 1, y + 2, LCD_COLOR_GRAY);
    y += 10;

    LCD_ShowString(&g_lcd, 8,     y,      "Ve:", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 20);
    LCD_ShowString(&g_lcd, 120,   y,      "Vn:", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 20);
    LCD_ShowString(&g_lcd, 8,     y + 24, "Vu:", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 20);

    LCD_FillArea(&g_lcd, 0, h - 45, w - 1, h - 43, LCD_COLOR_GRAY);
}

// 仅更新动态数值
static void UpdateHUD(const NavDisplayData_t* d)
{
    char buf[32];
    uint16_t w = g_lcd.width, h = g_lcd.height;

    snprintf(buf, sizeof(buf), "%+8.4f", d->roll);
    DrawValue(VX_VAL, 48, buf, LCD_COLOR_GREEN, 24);
    snprintf(buf, sizeof(buf), "%+8.4f", d->pitch);
    DrawValue(VX_VAL, 76, buf, LCD_COLOR_GREEN, 24);
    snprintf(buf, sizeof(buf), "%8.4f", d->yaw);
    DrawValue(VX_VAL, 104, buf, LCD_COLOR_GREEN, 24);

    snprintf(buf, sizeof(buf), "%.7f", d->latitude);
    DrawValue(60, 122+20, buf, LCD_COLOR_CYAN, 20);
    snprintf(buf, sizeof(buf), "%.7f", d->longitude);
    DrawValue(60, 146+20, buf, LCD_COLOR_CYAN, 20);
    snprintf(buf, sizeof(buf), "%.1f m", d->altitude);
    DrawValue(60, 170+20, buf, LCD_COLOR_CYAN, 20);

    snprintf(buf, sizeof(buf), "%+6.3f", d->ve);
    DrawValue(VX_VAL2, 190+35, buf, LCD_COLOR_YELLOW, 20);
    snprintf(buf, sizeof(buf), "%+6.3f", d->vn);
    DrawValue(VX_VN_VAL, 190+35, buf, LCD_COLOR_YELLOW, 20);
    snprintf(buf, sizeof(buf), "%+6.3f", d->vu);
    DrawValue(VX_VAL2, 214+35, buf, LCD_COLOR_YELLOW, 20);

    LCD_FillArea(&g_lcd, 0, h - 44, w - 1, h - 16, LCD_COLOR_BLACK);
    snprintf(buf, sizeof(buf), "GPS:%s  IMU:%uHz  PPS:%u",
             d->gps_valid ? "OK" : "NO",
             (unsigned)d->imu_rate, (unsigned)d->pps_count);
    LCD_ShowString(&g_lcd, 8, h - 36, buf,
                   d->gps_valid ? LCD_COLOR_GREEN : LCD_COLOR_RED, LCD_COLOR_BLACK, 16);
    snprintf(buf, sizeof(buf), "StdAtt:%.4f  StdPos:%.4f", d->std_att, d->std_pos);
    LCD_ShowString(&g_lcd, 8, h - 16, buf, LCD_COLOR_GRAY, LCD_COLOR_BLACK, 16);
}

void StartLCDTask(void* argument)
{
    (void)argument;
    osDelay(100);

    g_lcd.hspi     = &hspi5;
    g_lcd.dc_port  = LCD_DC_GPIO_Port;
    g_lcd.dc_pin   = LCD_DC_Pin;
    g_lcd.res_port = NULL;
    g_lcd.res_pin  = 0;

    LCD_Init(&g_lcd, &hspi5);
    LCD_SetDirection(&g_lcd, LCD_DIR_VERTICAL);
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);

    DrawStaticFrame();

    for (;;) {
        osSemaphoreAcquire(LcdSemHandleHandle, osWaitForever);
        UpdateHUD(&g_nav_display);
    }
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi)
{
    if (hspi->Instance == hspi5.Instance) {
        LCD_DMA_TxCpltCallback(hspi);
    }
}
