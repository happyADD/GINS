#include "LcdDriver.h"
#include "task.h"
#include "cmsis_os.h"
#include "spi.h"
#include "string.h"

// ===== HUD 演示数据 =====
NavDisplayData_t g_nav_display = {
    .roll = 2.5f, .pitch = -1.2f, .yaw = 128.6f,
    .latitude = 31.4140, .longitude = 121.4730,
    .altitude = 15.2f,
    .ve = 0.3f, .vn = 1.2f, .vu = -0.1f,
    .std_att = 0.0012f, .std_pos = 2.5f,
    .gps_valid = 1, .imu_rate = 100, .pps_count = 42,
};
extern osSemaphoreId_t LcdSemHandleHandle;

static LcdHandle_t g_lcd;

// ============================================================================
// HUD 渲染（直接绘制到屏幕）
// ============================================================================
static void RenderNavHUD(LcdHandle_t* lcd, const NavDisplayData_t* d)
{
    uint16_t w = lcd->width, h = lcd->height;

    LCD_Clear(lcd, LCD_COLOR_BLACK);

    LCD_FillArea(lcd, 0, 0, w, 38, LCD_COLOR_BLUE);
    LCD_ShowString(lcd, 8, 10, "GNSS-IMU Navigator", LCD_COLOR_WHITE, LCD_COLOR_BLUE, 24);

    uint16_t y = 48;
    LCD_ShowString(lcd, 8, y,  "Roll:",       LCD_COLOR_WHITE,  LCD_COLOR_BLACK, 24);
    LCD_ShowString(lcd, 80, y, "+002.5000",   LCD_COLOR_GREEN,  LCD_COLOR_BLACK, 24);
    y += 28;
    LCD_ShowString(lcd, 8, y,  "Pitch:",      LCD_COLOR_WHITE,  LCD_COLOR_BLACK, 24);
    LCD_ShowString(lcd, 80, y, "-001.2000",   LCD_COLOR_GREEN,  LCD_COLOR_BLACK, 24);
    y += 28;
    LCD_ShowString(lcd, 8, y,  "Yaw:",        LCD_COLOR_WHITE,  LCD_COLOR_BLACK, 24);
    LCD_ShowString(lcd, 80, y, "128.6000",    LCD_COLOR_GREEN,  LCD_COLOR_BLACK, 24);
    y += 36;

    LCD_FillArea(lcd, 0, y, w - 1, y + 2, LCD_COLOR_GRAY);
    y += 6;

    LCD_ShowString(lcd, 8, y, "Lat:", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 20);
    LCD_ShowString(lcd, 60, y, "31.4140000", LCD_COLOR_CYAN, LCD_COLOR_BLACK, 20);
    y += 24;
    LCD_ShowString(lcd, 8, y, "Lon:", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 20);
    LCD_ShowString(lcd, 60, y, "121.4730000", LCD_COLOR_CYAN, LCD_COLOR_BLACK, 20);
    y += 24;
    LCD_ShowString(lcd, 8, y, "Alt:", LCD_COLOR_WHITE, LCD_COLOR_BLACK, 20);
    LCD_ShowString(lcd, 60, y, "15.2 m", LCD_COLOR_CYAN, LCD_COLOR_BLACK, 20);
    y += 28;

    LCD_FillArea(lcd, 0, y, w - 1, y + 2, LCD_COLOR_GRAY);
    y += 6;

    LCD_ShowString(lcd, 8, y, "Ve:",      LCD_COLOR_WHITE,   LCD_COLOR_BLACK, 20);
    LCD_ShowString(lcd, 44, y, "+0.300", LCD_COLOR_YELLOW, LCD_COLOR_BLACK, 20);
    LCD_ShowString(lcd, 120, y, "Vn:",     LCD_COLOR_WHITE,   LCD_COLOR_BLACK, 20);
    LCD_ShowString(lcd, 156, y, "+1.200", LCD_COLOR_YELLOW, LCD_COLOR_BLACK, 20);
    y += 24;
    LCD_ShowString(lcd, 8, y, "Vu:",      LCD_COLOR_WHITE,   LCD_COLOR_BLACK, 20);
    LCD_ShowString(lcd, 44, y, "-0.100", LCD_COLOR_YELLOW, LCD_COLOR_BLACK, 20);
    y += 32;

    LCD_FillArea(lcd, 0, h - 45, w - 1, h - 43, LCD_COLOR_GRAY);
    LCD_ShowString(lcd, 8, h - 36, "GPS: OK  Rate: 100Hz  PPS: 42", LCD_COLOR_GREEN, LCD_COLOR_BLACK, 16);
    LCD_ShowString(lcd, 8, h - 16, "StdAtt:0.0012  StdPos:2.5", LCD_COLOR_GRAY, LCD_COLOR_BLACK, 16);
}

// ============================================================================
// LCD 屏显任务
// ============================================================================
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

    // 一次性绘制 HUD
    RenderNavHUD(&g_lcd, &g_nav_display);

    for (;;) { osDelay(1000); }
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi)
{
    if (hspi->Instance == hspi5.Instance) {
        LCD_DMA_TxCpltCallback(hspi);
    }
}
