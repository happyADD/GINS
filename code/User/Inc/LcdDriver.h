#ifndef __LCD_DRIVER_H
#define __LCD_DRIVER_H

#include "main.h"
#include <stdbool.h>

// ===== 屏幕物理参数 =====
#define LCD_WIDTH        240
#define LCD_HEIGHT       280          // 如需适配 DTCM 可改为 240
#define LCD_PIXEL_SIZE   2            // RGB565

// ===== 常用颜色 =====
#define LCD_COLOR_WHITE  0xFFFF
#define LCD_COLOR_BLACK  0x0000
#define LCD_COLOR_RED    0xF800
#define LCD_COLOR_GREEN  0x07E0
#define LCD_COLOR_BLUE   0x001F
#define LCD_COLOR_GRAY   0x8410

// ===== 屏幕方向 =====
typedef enum {
    LCD_DIR_VERTICAL = 0,
    LCD_DIR_HORIZONTAL,
    LCD_DIR_VERTICAL_180,
    LCD_DIR_HORIZONTAL_180
} LcdDirection_t;

// ===== LCD 句柄 =====
typedef struct {
    SPI_HandleTypeDef*  hspi;
    GPIO_TypeDef*       cs_port;   uint16_t cs_pin;
    GPIO_TypeDef*       dc_port;   uint16_t dc_pin;
    GPIO_TypeDef*       res_port;  uint16_t res_pin;
    uint16_t            width;
    uint16_t            height;
    LcdDirection_t      dir;
    volatile bool       is_busy;    // DMA 传输状态
} LcdHandle_t;

// ===== API =====
void LCD_Init(LcdHandle_t* lcd, SPI_HandleTypeDef* hspi);
void LCD_SetDirection(LcdHandle_t* lcd, LcdDirection_t dir);

// 同步绘制（初始化/单点画线用）
void LCD_Clear(LcdHandle_t* lcd, uint16_t color);
void LCD_DrawPoint(LcdHandle_t* lcd, uint16_t x, uint16_t y, uint16_t color);
void LCD_FillArea(LcdHandle_t* lcd, uint16_t xs, uint16_t ys, 
                  uint16_t xe, uint16_t ye, uint16_t color);

// 字符/字符串渲染
void LCD_ShowChar(LcdHandle_t* lcd, uint16_t x, uint16_t y, 
                  char ch, uint16_t fg, uint16_t bg, uint8_t size);
void LCD_ShowString(LcdHandle_t* lcd, uint16_t x, uint16_t y, 
                    const char* str, uint16_t fg, uint16_t bg, uint8_t size);

// 图片绘制
void LCD_DrawImage(LcdHandle_t* lcd, uint16_t x, uint16_t y, 
                   uint16_t w, uint16_t h, const uint8_t* data);

// ★ 异步帧刷新（DMA，非阻塞）
void LCD_UpdateFrameAsync(LcdHandle_t* lcd, const uint8_t* frame_buffer);

// DMA 回调（在 HAL_SPI_TxCpltCallback 中调用）
void LCD_DMA_TxCpltCallback(SPI_HandleTypeDef* hspi);
