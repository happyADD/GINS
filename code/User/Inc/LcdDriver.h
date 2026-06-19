#ifndef __LCD_DRIVER_H
#define __LCD_DRIVER_H

#include "main.h"
#include <stdbool.h>
#include "cmsis_os.h"

// ===== 屏幕物理参数 =====
#define LCD_WIDTH        240
#define LCD_HEIGHT       320
#define LCD_PIXEL_SIZE   2     // RGB565

// ===== 帧缓冲尺寸 =====
#define LCD_FRAME_W      240
#define LCD_FRAME_H      320
#define LCD_FRAME_BYTES  (LCD_FRAME_W * LCD_FRAME_H * LCD_PIXEL_SIZE)

// ===== 常用颜色 =====
#define LCD_COLOR_WHITE  0xFFFF
#define LCD_COLOR_BLACK  0x0000
#define LCD_COLOR_RED    0xF800
#define LCD_COLOR_GREEN  0x07E0
#define LCD_COLOR_BLUE   0x001F
#define LCD_COLOR_GRAY   0x8410
#define LCD_COLOR_YELLOW 0xFFE0
#define LCD_COLOR_CYAN   0x07FF

// ===== 屏幕方向 =====
typedef enum {
    LCD_DIR_VERTICAL = 0,
    LCD_DIR_HORIZONTAL,
    LCD_DIR_VERTICAL_180,
    LCD_DIR_HORIZONTAL_180
} LcdDirection_t;

// ===== LCD 句柄（CS 由 SPI 硬件 NSS 管理，无需软件控制） =====
typedef struct {
    SPI_HandleTypeDef*  hspi;
    GPIO_TypeDef*       dc_port;   uint16_t dc_pin;
    GPIO_TypeDef*       res_port;  uint16_t res_pin;
    uint16_t            width;
    uint16_t            height;
    LcdDirection_t      dir;
    volatile bool       is_busy;
} LcdHandle_t;

// ===== 导航显示数据（FusionTask → LcdTask 单向传递） =====
typedef struct {
    float    roll, pitch, yaw;        // deg
    double   latitude, longitude;     // deg
    float    altitude;                // m
    float    ve, vn, vu;             // m/s NEU
    float    std_att;                // 姿态标准差
    float    std_pos;                // 位置标准差
    uint32_t gps_valid;             // 0=无GPS, 1=有效
    uint32_t imu_rate;              // IMU 数据率 (Hz)
    uint32_t pps_count;             // GPS 报文计数
} NavDisplayData_t;

// ===== 外部共享变量（由 LcdTask.c 定义，导航任务写入） =====
extern NavDisplayData_t    g_nav_display;
extern osSemaphoreId_t     LcdSemHandleHandle;

// ===== API =====
void LCD_Init(LcdHandle_t* lcd, SPI_HandleTypeDef* hspi);
void LCD_SetDirection(LcdHandle_t* lcd, LcdDirection_t dir);

void LCD_Clear(LcdHandle_t* lcd, uint16_t color);
void LCD_DrawPoint(LcdHandle_t* lcd, uint16_t x, uint16_t y, uint16_t color);
void LCD_FillArea(LcdHandle_t* lcd, uint16_t xs, uint16_t ys,
                  uint16_t xe, uint16_t ye, uint16_t color);

void LCD_ShowChar(LcdHandle_t* lcd, uint16_t x, uint16_t y,
                  char ch, uint16_t fg, uint16_t bg, uint8_t size);
void LCD_ShowString(LcdHandle_t* lcd, uint16_t x, uint16_t y,
                    const char* str, uint16_t fg, uint16_t bg, uint8_t size);

void LCD_DrawImage(LcdHandle_t* lcd, uint16_t x, uint16_t y,
                   uint16_t w, uint16_t h, const uint8_t* data);

void LCD_UpdateFrameAsync(LcdHandle_t* lcd, const uint8_t* frame_buffer);
void LCD_DMA_TxCpltCallback(SPI_HandleTypeDef* hspi);

// ===== 帧缓冲像素操作（供 RenderNavDisplay 使用） =====
// MX=1: 列地址逆序，逻辑坐标 x → 物理存储位置 (w-1-x)
static inline void FB_SetPixel(uint8_t* fb, uint16_t w, uint16_t h,
                                uint16_t x, uint16_t y, uint16_t color) {
    if (x >= w || y >= h) return;
    uint32_t idx = ((uint32_t)y * w + x) * 2;
    fb[idx]     = (uint8_t)(color >> 8);
    fb[idx + 1] = (uint8_t)(color & 0xFF);
}

static inline void FB_FillRect(uint8_t* fb, uint16_t w, uint16_t h,
                                uint16_t x, uint16_t y,
                                uint16_t rw, uint16_t rh, uint16_t color) {
    if (x >= w || y >= h) return;
    if (x + rw > w) rw = w - x;
    if (y + rh > h) rh = h - y;
    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)(color & 0xFF);
    for (uint16_t row = y; row < y + rh; row++) {
        for (uint16_t col = x; col < x + rw; col++) {
            uint32_t idx = ((uint32_t)row * w + col) * 2;
            fb[idx] = hi; fb[idx + 1] = lo;
        }
    }
}

void FB_DrawChar(uint8_t* fb, uint16_t fw, uint16_t fh,
                 uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg, uint8_t size);
void FB_DrawString(uint8_t* fb, uint16_t fw, uint16_t fh,
                   uint16_t x, uint16_t y, const char* str, uint16_t fg, uint16_t bg, uint8_t size);
void FB_DrawStringF(uint8_t* fb, uint16_t fw, uint16_t fh,
                    uint16_t x, uint16_t y, uint16_t fg, uint16_t bg, uint8_t size,
                    const char* fmt, ...);

#endif
