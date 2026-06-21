#include "LcdDriver.h"
#include "LcdFont.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

/* ========================================================================== */
/* 帧缓冲 — 单例，150KB。32 字节对齐（Cache Line）。                             */
/* linker 通过 .ANY (+RW +ZI) 自动放入 AXI SRAM（DTCM 128KB 装不下 150KB）       */
/* ========================================================================== */
__attribute__((aligned(32))) uint16_t g_lcd_fb[LCD_HEIGHT][LCD_WIDTH];

/* ========================================================================== */
/* 内部状态                                                                    */
/* ========================================================================== */
static LCD_State_t    g_lcd_state    = LCD_INIT;
static int            g_lcd_err_step = 0;
static TaskHandle_t   g_lcd_task     = NULL;   // 用于 vTaskNotifyGiveFromISR

/* ========================================================================== */
/* DC 引脚控制 — BSRR + __DSB 确保在 NSS 拉低前稳定                             */
/* ========================================================================== */
static inline void DC_Cmd(void) {
    LCD_DC_GPIO_Port->BSRR = (uint32_t)LCD_DC_Pin << 16U;
    __DSB();
}
static inline void DC_Dat(void) {
    LCD_DC_GPIO_Port->BSRR = LCD_DC_Pin;
    __DSB();
}

/* ========================================================================== */
/* 软件 NSS（CS）控制 — 仅用于像素大块连续传输，让 ST7789 保持像素写入模式        */
/* SPI5 NSS=PH5，CubeMX 设 NSS=Software 后由代码手动操控                          */
/* ========================================================================== */
#define NSS_Low()  do { LCD_CS_GPIO_Port->BSRR = (uint32_t)LCD_CS_Pin << 16U; __DSB(); } while(0)
#define NSS_High() (LCD_CS_GPIO_Port->BSRR = LCD_CS_Pin)

/* ========================================================================== */
/* SPI 发送 — 阻塞式，超时自动重配外设（用于命令/参数路径）                      */
/* ========================================================================== */
static HAL_StatusTypeDef SPI_Tx(uint8_t *p, uint16_t n) {
    HAL_StatusTypeDef r = HAL_SPI_Transmit(&hspi5, p, n, SPI_TIMEOUT_MS);
    if (r != HAL_OK) {
        HAL_SPI_DeInit(&hspi5);
        HAL_SPI_Init(&hspi5);
    }
    osDelay(1);  // 给 ST7789 足够的命令间恢复时间
    return r;
}

/* ========================================================================== */
/* ST7789 命令原语                                                              */
/* ========================================================================== */
static void LCD_WriteCmd(uint8_t cmd) {
    DC_Cmd();
    SPI_Tx(&cmd, 1);
}

static void LCD_WriteData8(uint8_t data) {
    DC_Dat();
    SPI_Tx(&data, 1);
}

static void LCD_WriteDataBulk(const uint8_t *data, uint32_t len) {
    DC_Dat();
    SPI_Tx((uint8_t *)data, (uint16_t)len);
}

/* ========================================================================== */
/* 设置显示视窗（CASET+RASET 合并为一次命令帧）                                  */
/* ========================================================================== */
static void LCD_SetAddressWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    uint8_t buf[4];
    LCD_WriteCmd(0x2A);
    buf[0] = (uint8_t)(x0 >> 8);  buf[1] = (uint8_t)(x0 & 0xFF);
    buf[2] = (uint8_t)(x1 >> 8);  buf[3] = (uint8_t)(x1 & 0xFF);
    LCD_WriteDataBulk(buf, 4);
    LCD_WriteCmd(0x2B);
    buf[0] = (uint8_t)(y0 >> 8);  buf[1] = (uint8_t)(y0 & 0xFF);
    buf[2] = (uint8_t)(y1 >> 8);  buf[3] = (uint8_t)(y1 & 0xFF);
    LCD_WriteDataBulk(buf, 4);
    LCD_WriteCmd(0x2C);
}

/* ========================================================================== */
/* 带重试的命令发送（用于初始化序列）                                             */
/* ========================================================================== */
static LCD_Status_t LCD_SendCommand(uint8_t cmd, int *had_retry) {
    for (int retry = 0; retry < SPI_RETRY_MAX; retry++) {
        DC_Cmd();
        if (SPI_Tx(&cmd, 1) == HAL_OK) {
            if (retry > 0 && had_retry) *had_retry = 1;
            return LCD_STATUS_OK;
        }
        osDelay(1);
    }
    return LCD_STATUS_SPI_TIMEOUT;
}

static LCD_Status_t LCD_SendCommandData(uint8_t cmd, const uint8_t *data, uint16_t len, int *had_retry) {
    for (int retry = 0; retry < SPI_RETRY_MAX; retry++) {
        DC_Cmd();
        if (SPI_Tx(&cmd, 1) != HAL_OK) { osDelay(1); continue; }
        if (len > 0) {
            DC_Dat();
            if (SPI_Tx((uint8_t *)data, len) != HAL_OK) { osDelay(1); continue; }
        }
        if (retry > 0 && had_retry) *had_retry = 1;
        return LCD_STATUS_OK;
    }
    return LCD_STATUS_SPI_TIMEOUT;
}

/* ========================================================================== */
/* ST7789 初始化序列 (L1 重试, L2 失败累积)                                     */
/* ========================================================================== */
LCD_Status_t LCD_Init(void) {
    g_lcd_state = LCD_INIT;
    g_lcd_err_step = 0;
    int had_retry = 0;

    NSS_Low();

    /* --- [1] 退出睡眠 --- */
    if (LCD_SendCommand(0x11, &had_retry) != LCD_STATUS_OK) {
        g_lcd_state = LCD_ERR_HW;  g_lcd_err_step = 1;
        NSS_High();  return LCD_STATUS_SPI_TIMEOUT;
    }
    NSS_High();  osDelay(SLPOUT_DELAY_MS);  NSS_Low();

    /* --- [2] MADCTL: 0x00（脉冲 CS 锁存）--- */
    LCD_WriteCmd(0x36);
    LCD_WriteData8(0x00);
    NSS_High();  NSS_Low();

    /* --- [3] COLMOD: RGB565 --- */
    {
        uint8_t d = 0x05;
        if (LCD_SendCommandData(0x3A, &d, 1, &had_retry) != LCD_STATUS_OK) {
            g_lcd_state = LCD_ERR_HW;  g_lcd_err_step = 3;
            NSS_High();  return LCD_STATUS_SPI_TIMEOUT;
        }
    }
    NSS_High();  NSS_Low();

    /* --- [4] 电压/时序/伽马配置 --- */
    #define SEND_BLK(cmd, ...) do { \
        NSS_Low(); \
        uint8_t _b[] = { __VA_ARGS__ }; \
        if (LCD_SendCommandData(cmd, _b, sizeof(_b), &had_retry) != LCD_STATUS_OK) { \
            g_lcd_state = LCD_ERR_HW; g_lcd_err_step = 4; \
            NSS_High(); \
            return LCD_STATUS_SPI_TIMEOUT; \
        } \
        NSS_High(); \
    } while(0)

    SEND_BLK(0xB2, 0x0C, 0x0C, 0x00, 0x33, 0x33);   // PORCTRL
    SEND_BLK(0xB7, 0x35);                             // GCTRL
    SEND_BLK(0xBB, 0x19);                             // VCOMS
    SEND_BLK(0xC0, 0x2C);                             // LCMCTRL
    SEND_BLK(0xC2, 0x01);                             // VDVVRHEN
    SEND_BLK(0xC3, 0x12);                             // VRHS
    SEND_BLK(0xC4, 0x20);                             // VDVS
    SEND_BLK(0xC6, 0x0F);                             // FRCTRL2: 60Hz
    SEND_BLK(0xD0, 0xA4, 0xA1);                       // PWCTRL1
    SEND_BLK(0xE0, 0xD0,0x04,0x0D,0x11,0x13,0x2B,0x3F,0x54,0x4C,0x18,0x0D,0x0B,0x1F,0x23);
    SEND_BLK(0xE1, 0xD0,0x04,0x0C,0x11,0x13,0x2C,0x3F,0x44,0x51,0x2F,0x1F,0x1F,0x20,0x23);
    #undef SEND_BLK

    /* --- [5] INVON + DISPON --- */
    NSS_Low();
    if (LCD_SendCommand(0x21, &had_retry) != LCD_STATUS_OK) {
        g_lcd_state = LCD_ERR_HW;  g_lcd_err_step = 5;
        NSS_High();  return LCD_STATUS_SPI_TIMEOUT;
    }
    NSS_High();  NSS_Low();
    if (LCD_SendCommand(0x29, &had_retry) != LCD_STATUS_OK) {
        g_lcd_state = LCD_ERR_HW;  g_lcd_err_step = 5;
        NSS_High();  return LCD_STATUS_SPI_TIMEOUT;
    }
    NSS_High();  NSS_Low();

    /* --- [6] MADCTL: 直调 LCD_WriteCmd+Data --- */
    LCD_WriteCmd(0x36);
    LCD_WriteData8(0x00);
    NSS_High();

    /* --- 背光由调用者 (LcdTask) 控制 --- */

    g_lcd_state = had_retry ? LCD_WARN : LCD_OK;
    NSS_High();
    return LCD_STATUS_OK;
}

/* ========================================================================== */
/* 渲染 API — 全部操作 g_lcd_fb，零 SPI                                         */
/* ========================================================================== */

void LCD_Clear(uint16_t color) {
    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)(color & 0xFF);
    uint16_t *p = &g_lcd_fb[0][0];
    for (uint32_t i = 0; i < (uint32_t)LCD_WIDTH * LCD_HEIGHT; i++) {
        p[i] = (uint16_t)((hi << 8) | lo);
    }
}

void LCD_DrawPoint(uint16_t x, uint16_t y, uint16_t color) {
    if (x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    g_lcd_fb[y][x] = color;
}

void LCD_FillArea(uint16_t xs, uint16_t ys, uint16_t xe, uint16_t ye, uint16_t color) {
    if (xs >= LCD_WIDTH || ys >= LCD_HEIGHT) return;
    if (xe >= LCD_WIDTH)  xe = LCD_WIDTH  - 1;
    if (ye >= LCD_HEIGHT) ye = LCD_HEIGHT - 1;
    for (uint16_t y = ys; y <= ye; y++) {
        for (uint16_t x = xs; x <= xe; x++) {
            g_lcd_fb[y][x] = color;
        }
    }
}

/* ========================================================================== */
/* 字符渲染 — 复用 LcdFont.c ASCII 字库，绘制到帧缓冲                           */
/* ========================================================================== */

/* 获取字库指针（size 值: 12, 16, 20, 24, 32） */
static const pFONT *LCD_GetFont(uint8_t size) {
    switch (size) {
        case 12: return &ASCII_Font12;
        case 16: return &ASCII_Font16;
        case 20: return &ASCII_Font20;
        case 24: return &ASCII_Font24;
        case 32: return &ASCII_Font32;
        default: return NULL;
    }
}

void LCD_ShowChar(uint16_t x, uint16_t y, char ch,
                  uint16_t fg, uint16_t bg, uint8_t size) {
    if (x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    if (ch < ' ' || ch > '~') return;

    const pFONT *font = LCD_GetFont(size);
    if (!font) return;

    uint16_t fw = font->Width;
    uint16_t fh = font->Height;
    if (x + fw > LCD_WIDTH || y + fh > LCD_HEIGHT) return;

    uint16_t offset = (uint16_t)(ch - ' ') * font->Sizes;
    uint16_t bytes_per_row = font->Sizes / fh;  // 每行的字节数

    for (uint16_t row = 0; row < fh; row++) {
        for (uint16_t col = 0; col < fw; col++) {
            uint16_t byte_idx = offset + row * bytes_per_row + (col / 8);
            uint8_t  bit_idx  = col & 7;           /* LSB-first，匹配旧代码字库顺序 */
            uint8_t  pixel    = (font->pTable[byte_idx] >> bit_idx) & 0x01;
            g_lcd_fb[y + row][x + col] = pixel ? fg : bg;
        }
    }
}

void LCD_ShowString(uint16_t x, uint16_t y, const char *str,
                    uint16_t fg, uint16_t bg, uint8_t size) {
    uint8_t step = size / 2;  /* 半角字符宽度 ≈ size/2 */
    while (*str) {
        if (x + step > LCD_WIDTH) { x = 0; y += size; }
        if (y + size > LCD_HEIGHT) break;
        LCD_ShowChar(x, y, *str, fg, bg, size);
        x += step;
        str++;
    }
}

void LCD_Printf(uint16_t x, uint16_t y, uint16_t fg, uint16_t bg, uint8_t size,
                const char *fmt, ...) {
    char buf[64];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    LCD_ShowString(x, y, buf, fg, bg, size);
}

/* ========================================================================== */
/* 帧缓冲刷新 — 唯一的 SPI 传输入口                                            */
/* 使用阻塞 SPI 分块发送（uint16_t 限制），不用 DMA，避免 FreeRTOS 通知链路异常     */
/* NDTR 为 16-bit，单次 SPI 发送 ≤ 65535 字节，帧缓冲 153600 需分 3 块           */
/* ========================================================================== */
LCD_Status_t LCD_FlushFrameBuffer(void) {
    if (g_lcd_state != LCD_OK && g_lcd_state != LCD_WARN) {
        return LCD_STATUS_INVALID_ARG;
    }

    /* ── 1. 字节序转换：LE → BE（ST7789 期望 MSB 在前） ── */
    {
        uint8_t *fb = (uint8_t*)g_lcd_fb;
        for (uint32_t i = 0; i < sizeof(g_lcd_fb); i += 2) {
            uint8_t tmp = fb[i];
            fb[i]       = fb[i + 1];
            fb[i + 1]   = tmp;
        }
    }

    /* ── 2. 发送：软件 NSS + 一次 CASET/RASET + 裸像素分块 ──
       使用软件 NSS（CubeMX: SPI5 NSS=Software），全程 CS 保持低，
       ST7789 连续接收像素不退出写入模式。CASET/RASET 仅设一次全屏窗口。 */
    uint32_t sent = 0;
    {
        uint8_t *fb_ptr    = (uint8_t*)g_lcd_fb;
        uint32_t remaining = sizeof(g_lcd_fb);

        /* --- 拉低 NSS，开始连续 SPI 会话 --- */
        NSS_Low();

        /* --- 全局 CASET + RASET（全屏 [0,239]×[0,319]，含 0x2C）--- */
        LCD_SetAddressWindow(0, 0, LCD_WIDTH - 1, LCD_HEIGHT - 1);
        DC_Dat();

        /* --- 分块发送纯像素数据（HAL_SPI_Transmit uint16_t 限制） --- */
        /* ────────────────────────────────────────────────
           DMA 模式（未来启用 — 需 SCB_CleanDCache_by_Addr）
           ────────────────────────────────────────────────
        #if 0
            SCB_CleanDCache_by_Addr((void*)g_lcd_fb, sizeof(g_lcd_fb));
            if (HAL_SPI_Transmit_DMA(&hspi5, (uint8_t*)g_lcd_fb, sizeof(g_lcd_fb)) != HAL_OK) {
                sent = 0; break;
            }
            sent = sizeof(g_lcd_fb);
        #endif
           ──────────────────────────────────────────────── */
        while (remaining > 0) {
            uint16_t chunk = (remaining > DMA_CHUNK_SIZE)
                           ? (uint16_t)DMA_CHUNK_SIZE
                           : (uint16_t)remaining;

            if (HAL_SPI_Transmit(&hspi5, fb_ptr, chunk, SPI_TIMEOUT_MS) != HAL_OK) {
                break;
            }
            fb_ptr    += chunk;
            remaining -= chunk;
            sent      += chunk;
        }

        /* --- 释放 NSS --- */
        NSS_High();
    }

    /* ── 3. 恢复字节序：BE → LE（后续渲染写 LE uint16_t） ── */
    {
        uint8_t *fb = (uint8_t*)g_lcd_fb;
        for (uint32_t i = 0; i < sizeof(g_lcd_fb); i += 2) {
            uint8_t tmp = fb[i];
            fb[i]       = fb[i + 1];
            fb[i + 1]   = tmp;
        }
    }
    return (sent == sizeof(g_lcd_fb)) ? LCD_STATUS_OK : LCD_STATUS_SPI_TIMEOUT;
}

/* ========================================================================== */
/* DMA 发送完成回调（由 HAL_SPI_TxCpltCallback 转发）                            */
/* 硬件 NSS 由 SPI 外设自动释放，仅需通知 LcdTask                                */
/* ========================================================================== */
void LCD_DMA_TxCpltCallback(void) {
    if (g_lcd_task) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(g_lcd_task, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/* ========================================================================== */
/* 状态查询                                                                    */
/* ========================================================================== */
LCD_State_t LCD_GetState(void) { return g_lcd_state; }

const char *LCD_GetErrorString(void) {
    switch (g_lcd_state) {
        case LCD_OK:     return "OK";
        case LCD_INIT:   return "INIT";
        case LCD_WARN:   return "WARN";
        case LCD_ERR_HW: {
            static char err[32];
            snprintf(err, sizeof(err), "HW_ERR step=%d", g_lcd_err_step);
            return err;
        }
        default: return "UNKNOWN";
    }
}

/* ========================================================================== */
/* 注册 LcdTask 句柄 — 由 LcdTask 在 main 中调用                                */
/* ========================================================================== */
void LCD_RegisterTask(TaskHandle_t task) {
    g_lcd_task = task;
}
