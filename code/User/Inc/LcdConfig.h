#ifndef __LCD_CONFIG_H
#define __LCD_CONFIG_H

#include <stdint.h>

/* ========================================================================== */
/* 屏幕物理参数                                                                 */
/* ========================================================================== */
#define LCD_WIDTH        240
#define LCD_HEIGHT       320
#define LCD_PIXEL_SIZE   2           // RGB565: 2 bytes/pixel
#define LCD_FB_BYTES     (LCD_WIDTH * LCD_HEIGHT * LCD_PIXEL_SIZE)  // 153600

/* ========================================================================== */
/* 常用颜色 (RGB565)                                                            */
/* ========================================================================== */
#define COLOR_WHITE  0xFFFF
#define COLOR_BLACK  0x0000
#define COLOR_RED    0xF800
#define COLOR_GREEN  0x07E0
#define COLOR_BLUE   0x001F
#define COLOR_GRAY   0x8410
#define COLOR_YELLOW 0xFFE0
#define COLOR_CYAN   0x07FF
#define COLOR_DKBLUE 0x0011

/* ========================================================================== */
/* 超时与重试                                                                   */
/* ========================================================================== */
#define SPI_TIMEOUT_MS     500       // 单次 SPI 发送超时，适配低速 + 大块传输
#define SPI_RETRY_MAX      3         // 命令重试最大次数
#define DMA_TIMEOUT_MS     100       // DMA 完成等待超时
#define DMA_CHUNK_SIZE     65534     // 偶数，确保像素边界对齐，单次 SPI ≤65535 字节

/* ========================================================================== */
/* 初始化时序 (ms)                                                              */
/* ========================================================================== */
#define PWRON_DELAY_MS     1000      // 上电后等待 ST7789 稳定（冷启动需额外裕量）
#define SWRESET_DELAY_MS   150       // 软件复位后等待 (>120ms)
#define SLPOUT_DELAY_MS    120       // 退出睡眠后等待

/* ========================================================================== */
/* 状态码                                                                       */
/* ========================================================================== */
typedef enum {
    LCD_OK       = 0,    // 正常工作中
    LCD_INIT     = 1,    // 初始化进行中
    LCD_WARN     = 2,    // 发生过可恢复错误
    LCD_ERR_HW   = 3     // 硬件故障，停止渲染
} LCD_State_t;

typedef enum {
    LCD_STATUS_OK           = 0,
    LCD_STATUS_SPI_TIMEOUT  = -1,
    LCD_STATUS_DMA_TIMEOUT  = -2,
    LCD_STATUS_INVALID_ARG  = -3
} LCD_Status_t;

#endif /* __LCD_CONFIG_H */
