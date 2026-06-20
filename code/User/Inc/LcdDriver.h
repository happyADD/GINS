#ifndef __LCD_DRIVER_H
#define __LCD_DRIVER_H

#include "LcdConfig.h"
#include "main.h"
#include "spi.h"
#include "gpio.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 帧缓冲 — 单例，分配在 AXI SRAM (0x24000000)                                  */
/* ========================================================================== */
extern uint16_t g_lcd_fb[LCD_HEIGHT][LCD_WIDTH];

/* ========================================================================== */
/* 基础渲染 API（纯写帧缓冲，零 SPI 操作）                                       */
/* ========================================================================== */
void LCD_Clear(uint16_t color);
void LCD_DrawPoint(uint16_t x, uint16_t y, uint16_t color);
void LCD_FillArea(uint16_t xs, uint16_t ys, uint16_t xe, uint16_t ye, uint16_t color);

/* ========================================================================== */
/* 字符串渲染（使用 LcdFont.c 字库）                                            */
/* ========================================================================== */
void LCD_ShowChar(uint16_t x, uint16_t y, char ch,
                  uint16_t fg, uint16_t bg, uint8_t size);
void LCD_ShowString(uint16_t x, uint16_t y, const char *str,
                    uint16_t fg, uint16_t bg, uint8_t size);

/* ========================================================================== */
/* printf 风格（内部 snprintf + LCD_ShowString，省栈空间）                       */
/* ========================================================================== */
void LCD_Printf(uint16_t x, uint16_t y, uint16_t fg, uint16_t bg, uint8_t size,
                const char *fmt, ...);

/* ========================================================================== */
/* 初始化与传输                                                                */
/* ========================================================================== */
LCD_Status_t LCD_Init(void);
LCD_Status_t LCD_FlushFrameBuffer(void);
LCD_State_t  LCD_GetState(void);
const char  *LCD_GetErrorString(void);

/* ========================================================================== */
/* DMA 完成回调（由 HAL_SPI_TxCpltCallback 转发调用）                            */
/* ========================================================================== */
void LCD_DMA_TxCpltCallback(void);

/* ========================================================================== */
/* 任务注册（由 LcdTask 调用，用于 DMA 完成通知）                                */
/* ========================================================================== */
void LCD_RegisterTask(TaskHandle_t task);

#ifdef __cplusplus
}
#endif

#endif /* __LCD_DRIVER_H */
