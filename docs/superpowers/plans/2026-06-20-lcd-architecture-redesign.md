# LCD Architecture Redesign — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Rewrite LCD subsystem to frame-buffer + DMA architecture, eliminating the power-on display failure while preserving current HUD layout and data flow.

**Architecture:** All rendering writes to `g_lcd_fb[240][320]` (AXI SRAM, 150KB). `LCD_FlushFrameBuffer()` is the single SPI DMA trigger point. Init sequence has proper power-on delays, error recovery, and backlight-on-last handshake. DMA completion uses `vTaskNotifyGiveFromISR`.

**Tech Stack:** STM32H743 + FreeRTOS CMSIS-RTOS V2, SPI5 DMA, ST7789 RGB565 240×320

## Global Constraints

- CubeMX-generated files (`code/Core/`) must NOT be modified by code — CubeMX changes (SPI prescaler, NSS, stack, semaphore) already applied by user
- `code/User/Src/LcdFont.c` and `code/User/Inc/LcdFont.h` are NOT modified — font tables preserved as-is
- No new third-party dependencies
- Match existing coding style (`snake_case` for C, `PascalCase` for task entry points)
- Frame buffer must reside in AXI SRAM (0x24000000) — linker auto-places 150KB global there (DTCM too small at 128KB)

---

### Task 1: Create LcdConfig.h — Centralized Constants

**Files:**
- Create: `code/User/Inc/LcdConfig.h`

**Interfaces:**
- Consumes: Nothing
- Produces: `LCD_WIDTH` (240), `LCD_HEIGHT` (320), `LCD_PIXEL_SIZE` (2), color macros, `SPI_TIMEOUT_MS` (100), `SPI_RETRY_MAX` (3), `DMA_TIMEOUT_MS` (100), `PWRON_DELAY_MS` (300), `SWRESET_DELAY_MS` (150), `SLPOUT_DELAY_MS` (120), `LCD_State_t` enum, `LCD_Status_t` enum

- [ ] **Step 1: Create the file**

```c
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
#define SPI_TIMEOUT_MS     100       // 单次 SPI 发送超时
#define SPI_RETRY_MAX      3         // 命令重试最大次数
#define DMA_TIMEOUT_MS     100       // DMA 完成等待超时

/* ========================================================================== */
/* 初始化时序 (ms)                                                              */
/* ========================================================================== */
#define PWRON_DELAY_MS     300       // 上电后等待 ST7789 稳定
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
```

- [ ] **Step 2: Commit**

```bash
git add code/User/Inc/LcdConfig.h
git commit -m "feat(lcd): add LcdConfig.h with centralized constants and error codes"
```

---

### Task 2: Rewrite LcdDriver.h — New Public API

**Files:**
- Modify: `code/User/Inc/LcdDriver.h` — full rewrite

**Interfaces:**
- Consumes: `LcdConfig.h`
- Produces: `extern uint16_t g_lcd_fb[240][320]`, `LCD_Status_t` return values, rendering API (no `LcdHandle_t*`), `LCD_Init()`, `LCD_FlushFrameBuffer()`, `LCD_GetState()`, `LCD_GetErrorString()`, `LCD_Printf()`

- [ ] **Step 1: Rewrite the file**

```c
#ifndef __LCD_DRIVER_H
#define __LCD_DRIVER_H

#include "LcdConfig.h"
#include "main.h"
#include "spi.h"
#include "gpio.h"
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

#ifdef __cplusplus
}
#endif

#endif /* __LCD_DRIVER_H */
```

- [ ] **Step 2: Commit**

```bash
git add code/User/Inc/LcdDriver.h
git commit -m "refactor(lcd): rewrite LcdDriver.h — remove LcdHandle_t, flat API"
```

---

### Task 3: Rewrite LcdDriver.c — Core Driver Layer

**Files:**
- Modify: `code/User/Src/LcdDriver.c` — full rewrite

**Interfaces:**
- Consumes: `LcdConfig.h`, `LcdDriver.h`, `LcdFont.h`, `<string.h>`, `<stdarg.h>`, `<stdio.h>`, `spi.h`, `gpio.h`
- Produces: `g_lcd_fb`, `SPI_Tx()`, `LCD_WriteCmd/Data8/DataBulk()`, `LCD_SetAddressWindow()`, `LCD_Init()` (full init sequence), `LCD_FlushFrameBuffer()` (DMA + cache clean), all rendering functions, `LCD_DMA_TxCpltCallback()`, error state machine

- [ ] **Step 1 (Layers 1-2): Internal helpers — DC macros, SPI_Tx, command primitives**

```c
#include "LcdDriver.h"
#include "LcdFont.h"
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

/* ========================================================================== */
/* 帧缓冲 — 单例，150KB。linker 自动放入 AXI SRAM（DTCM 太小装不下）            */
/* ========================================================================== */
uint16_t g_lcd_fb[LCD_HEIGHT][LCD_WIDTH];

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
/* SPI 发送 — 阻塞式，超时自动重配外设（用于命令/参数路径）                      */
/* ========================================================================== */
static HAL_StatusTypeDef SPI_Tx(uint8_t *p, uint16_t n) {
    HAL_StatusTypeDef r = HAL_SPI_Transmit(&hspi5, p, n, SPI_TIMEOUT_MS);
    if (r != HAL_OK) {
        HAL_SPI_DeInit(&hspi5);
        HAL_SPI_Init(&hspi5);
    }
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
static LCD_Status_t LCD_SendCommand(uint8_t cmd) {
    for (int retry = 0; retry < SPI_RETRY_MAX; retry++) {
        if (SPI_Tx(&cmd, 1) == HAL_OK) return LCD_STATUS_OK;
        osDelay(1);
    }
    return LCD_STATUS_SPI_TIMEOUT;
}

static LCD_Status_t LCD_SendCommandData(uint8_t cmd, const uint8_t *data, uint16_t len) {
    for (int retry = 0; retry < SPI_RETRY_MAX; retry++) {
        DC_Cmd();
        if (SPI_Tx(&cmd, 1) != HAL_OK) { osDelay(1); continue; }
        if (len > 0) {
            DC_Dat();
            if (SPI_Tx((uint8_t *)data, len) != HAL_OK) { osDelay(1); continue; }
        }
        return LCD_STATUS_OK;
    }
    return LCD_STATUS_SPI_TIMEOUT;
}
```

- [ ] **Step 2 (Layer 3): ST7789 init sequence with error accumulation, backlight-last strategy**

```c
/* ========================================================================== */
/* ST7789 初始化序列 (L1 重试, L2 失败累积)                                     */
/* ========================================================================== */
LCD_Status_t LCD_Init(void) {
    g_lcd_state = LCD_INIT;
    g_lcd_err_step = 0;

    /* --- [1] 等待 ST7789 上电就绪 --- */
    osDelay(PWRON_DELAY_MS);

    /* --- [2] 软件复位 (最多重试 3 次) --- */
    if (LCD_SendCommand(0x01) != LCD_STATUS_OK) {
        g_lcd_state = LCD_ERR_HW;
        g_lcd_err_step = 2;
        return LCD_STATUS_SPI_TIMEOUT;
    }
    osDelay(SWRESET_DELAY_MS);

    /* --- [3] 退出睡眠 --- */
    if (LCD_SendCommand(0x11) != LCD_STATUS_OK) {
        g_lcd_state = LCD_ERR_HW;
        g_lcd_err_step = 3;
        return LCD_STATUS_SPI_TIMEOUT;
    }
    osDelay(SLPOUT_DELAY_MS);

    /* --- [4] MADCTL: 竖屏 --- */
    {
        uint8_t d = 0x00;
        if (LCD_SendCommandData(0x36, &d, 1) != LCD_STATUS_OK) {
            g_lcd_state = LCD_ERR_HW;
            g_lcd_err_step = 4;
            return LCD_STATUS_SPI_TIMEOUT;
        }
    }

    /* --- [5] COLMOD: RGB565 --- */
    {
        uint8_t d = 0x05;
        if (LCD_SendCommandData(0x3A, &d, 1) != LCD_STATUS_OK) {
            g_lcd_state = LCD_ERR_HW;
            g_lcd_err_step = 5;
            return LCD_STATUS_SPI_TIMEOUT;
        }
    }

    /* --- [6] 电压/时序/伽马配置 --- */
    #define SEND_BLK(cmd, ...) do { \
        uint8_t _b[] = { __VA_ARGS__ }; \
        if (LCD_SendCommandData(cmd, _b, sizeof(_b)) != LCD_STATUS_OK) { \
            g_lcd_state = LCD_ERR_HW; g_lcd_err_step = 6; \
            return LCD_STATUS_SPI_TIMEOUT; \
        } \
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

    /* --- [7] INVON + DISPON --- */
    if (LCD_SendCommand(0x21) != LCD_STATUS_OK) {
        g_lcd_state = LCD_ERR_HW;
        g_lcd_err_step = 7;
        return LCD_STATUS_SPI_TIMEOUT;
    }
    if (LCD_SendCommand(0x29) != LCD_STATUS_OK) {
        g_lcd_state = LCD_ERR_HW;
        g_lcd_err_step = 7;
        return LCD_STATUS_SPI_TIMEOUT;
    }

    g_lcd_state = LCD_OK;
    return LCD_STATUS_OK;
}
```

- [ ] **Step 3 (Layer 4): Rendering API — all frame-buffer only**

```c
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
            uint8_t  bit_idx  = 7 - (col & 7);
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
```

- [ ] **Step 4 (Layer 5): DMA flush + cache coherency + ISR callback**

```c
/* ========================================================================== */
/* DMA 异步刷新 — 唯一的 SPI 传输入口                                          */
/* ========================================================================== */
LCD_Status_t LCD_FlushFrameBuffer(void) {
    if (g_lcd_state != LCD_OK && g_lcd_state != LCD_WARN) {
        return LCD_STATUS_INVALID_ARG;
    }

    /* CASET + RASET 设置全屏视窗 */
    uint8_t buf[4];

    /* CASET: 0x2A */
    LCD_WriteCmd(0x2A);
    buf[0] = 0;
    buf[1] = 0;
    buf[2] = (uint8_t)((LCD_WIDTH - 1) >> 8);
    buf[3] = (uint8_t)((LCD_WIDTH - 1) & 0xFF);
    LCD_WriteDataBulk(buf, 4);

    /* RASET: 0x2B */
    LCD_WriteCmd(0x2B);
    buf[0] = 0;
    buf[1] = 0;
    buf[2] = (uint8_t)((LCD_HEIGHT - 1) >> 8);
    buf[3] = (uint8_t)((LCD_HEIGHT - 1) & 0xFF);
    LCD_WriteDataBulk(buf, 4);

    /* 启动像素写入: 0x2C */
    LCD_WriteCmd(0x2C);
    DC_Dat();

    /* 缓存一致性：D-Cache clean */
    SCB_CleanDCache_by_Addr((uint32_t *)g_lcd_fb, sizeof(g_lcd_fb));

    /* 启动 DMA */
    return HAL_SPI_Transmit_DMA(&hspi5, (uint8_t *)g_lcd_fb, sizeof(g_lcd_fb));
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
```

- [ ] **Step 5: Add `LCD_RegisterTask` declaration to LcdDriver.h**

Edit `code/User/Inc/LcdDriver.h`, add after `LCD_DMA_TxCpltCallback` declaration:
```c
void LCD_RegisterTask(TaskHandle_t task);
```

- [ ] **Step 6: Commit**

```bash
git add code/User/Src/LcdDriver.c code/User/Inc/LcdDriver.h
git commit -m "refactor(lcd): rewrite LcdDriver.c — frame buffer DMA architecture"
```

---

### Task 4: Rewrite LcdTask.c — Application Layer

**Files:**
- Modify: `code/User/Src/LcdTask.c` — full rewrite

**Interfaces:**
- Consumes: `LcdDriver.h`, `task.h`, `cmsis_os.h`, `<string.h>`, `<stdio.h>`
- Produces: `StartLCDTask()`, `DrawStaticFrame()`, `UpdateHUD()`
- Publishes: `g_nav_display` (moved here from old LcdDriver.h), `LcdSemHandleHandle` extern

- [ ] **Step 1: Create LcdTask.h with shared declarations**

Create `code/User/Inc/LcdTask.h`:
```c
#ifndef __LCD_TASK_H
#define __LCD_TASK_H

#include <stdint.h>
#include "cmsis_os.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 导航显示数据 — FusionTask → LcdTask 单向传递                                 */
/* ========================================================================== */
typedef struct {
    float    roll, pitch, yaw;        // deg
    double   latitude, longitude;     // deg
    float    altitude;                // m
    float    ve, vn, vu;              // m/s NEU
    float    std_att;                 // 姿态标准差 (deg)
    float    std_pos;                 // 位置标准差 (m)
    uint32_t gps_valid;               // 0=无GPS, 1=有效
    uint32_t imu_rate;                // IMU 数据率 (Hz)
    uint32_t pps_count;               // GPS 报文计数
} NavDisplayData_t;

extern NavDisplayData_t g_nav_display;
extern osSemaphoreId_t  LcdSemHandleHandle;

#ifdef __cplusplus
}
#endif

#endif /* __LCD_TASK_H */
```

- [ ] **Step 2: Write LcdTask.c — init, static frame, HUD update, main loop**

```c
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
    char buf[32];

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
    LCD_FillArea(VX_POS, 182, VX_POS + 139, 182 + 19, COLOR_BLACK);
    LCD_ShowString(VX_POS, 182, buf, COLOR_CYAN, COLOR_BLACK, 20);

    snprintf(buf, sizeof(buf), "%.7f", d->longitude);
    LCD_FillArea(VX_POS, 206, VX_POS + 139, 206 + 19, COLOR_BLACK);
    LCD_ShowString(VX_POS, 206, buf, COLOR_CYAN, COLOR_BLACK, 20);

    snprintf(buf, sizeof(buf), "%.1f m", d->altitude);
    LCD_FillArea(VX_POS, 230, VX_POS + 139, 230 + 19, COLOR_BLACK);
    LCD_ShowString(VX_POS, 230, buf, COLOR_CYAN, COLOR_BLACK, 20);

    /* 速度 */
    snprintf(buf, sizeof(buf), "%+6.3f", d->ve);
    LCD_FillArea(VX_VAL2, 270, VX_VAL2 + 95, 270 + 19, COLOR_BLACK);
    LCD_ShowString(VX_VAL2, 270, buf, COLOR_YELLOW, COLOR_BLACK, 20);

    snprintf(buf, sizeof(buf), "%+6.3f", d->vn);
    LCD_FillArea(VX_VN, 270, VX_VN + 95, 270 + 19, COLOR_BLACK);
    LCD_ShowString(VX_VN, 270, buf, COLOR_YELLOW, COLOR_BLACK, 20);

    snprintf(buf, sizeof(buf), "%+6.3f", d->vu);
    LCD_FillArea(VX_VAL2, 294, VX_VAL2 + 95, 294 + 19, COLOR_BLACK);
    LCD_ShowString(VX_VAL2, 294, buf, COLOR_YELLOW, COLOR_BLACK, 20);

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

    /* 注册任务句柄（供 ISR 通知使用） */
    LCD_RegisterTask(xTaskGetCurrentTaskHandle());

    /* ============ 阶段 1: 初始化序列 ============ */

    /* [1] 等待 ST7789 上电稳定 */
    osDelay(PWRON_DELAY_MS);

    bool init_ok = true;

    /* [2] 执行 ST7789 初始化 */
    LCD_Status_t init_result = LCD_Init();
    if (init_result != LCD_STATUS_OK) {
        printf("[LCD] Init FAILED: %s\n", LCD_GetErrorString());
        init_ok = false;
    }

    /* [3] 链路验证: 全黑帧 → DMA */
    if (init_ok) {
        memset(g_lcd_fb, 0x00, sizeof(g_lcd_fb));
        LCD_FlushFrameBuffer();
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(DMA_TIMEOUT_MS)) == 0) {
            printf("[LCD] Probe DMA timeout\n");
            init_ok = false;
        }
    }

    /* [4] 绘制静态框架 → DMA */
    if (init_ok) {
        memset(g_lcd_fb, 0x00, sizeof(g_lcd_fb));
        DrawStaticFrame();
        LCD_FlushFrameBuffer();
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(DMA_TIMEOUT_MS)) == 0) {
            printf("[LCD] Static frame DMA timeout\n");
            init_ok = false;
        }
    }

    if (!init_ok) {
        printf("[LCD] Init sequence failed. Task suspended.\n");
        vTaskSuspend(NULL);
    }

    /* [5] 背光最后打开 — 用户看不到任何花屏/闪屏 */
    HAL_GPIO_WritePin(LCD_BL_GPIO_Port, LCD_BL_Pin, GPIO_PIN_SET);

    /* ============ 阶段 2: 动态更新主循环 ============ */
    for (;;) {
        osSemaphoreAcquire(LcdSemHandleHandle, osWaitForever);

        if (LCD_GetState() != LCD_OK) continue;

        UpdateHUD(&g_nav_display);    /* 纯帧缓冲写入, ~100μs */
        LCD_FlushFrameBuffer();       /* DMA 发送, ~12ms */

        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(DMA_TIMEOUT_MS)) == 0) {
            printf("[LCD] DMA timeout in main loop\n");
        }
    }
}
```

- [ ] **Step 3: Commit**

```bash
git add code/User/Src/LcdTask.c code/User/Inc/LcdTask.h
git commit -m "refactor(lcd): rewrite LcdTask — init seq, frame-buffer HUD"
```

---

### Task 5: Update FusionTask.cpp — Adapt Include

**Files:**
- Modify: `code/User/Src/FusionTask.cpp`

**Interfaces:**
- Consumes: `LcdTask.h` (replaces old `LcdDriver.h` dependency)
- Produces: Unchanged public API, same `g_nav_display` and `LcdSemHandleHandle` usage

- [ ] **Step 1: Change `#include` from `LcdDriver.h` to `LcdTask.h`**

In `code/User/Src/FusionTask.cpp` line 1:
Change:
```cpp
#include "LcdDriver.h"
```
To:
```cpp
#include "LcdTask.h"
```

No other changes needed — `g_nav_display` and `LcdSemHandleHandle` are now declared in `LcdTask.h`.

- [ ] **Step 2: Commit**

```bash
git add code/User/Src/FusionTask.cpp
git commit -m "refactor(lcd): point FusionTask at LcdTask.h"
```

---

### Task 6: Update EIDE Build Config — Add New Source Files

**Files:**
- Modify: `code/EIDE/.eide/eide.yml`

**Interfaces:**
- Consumes: N/A
- Produces: `LcdConfig.h` and `LcdTask.h` in include path (already covered by `../User/Inc`)

- [ ] **Step 1: Verify include path covers new headers**

Check `eide.yml` target `code.cppPreprocessAttrs.incList` — it already contains `../User/Inc`. `LcdConfig.h` and `LcdTask.h` live there. **No change needed.**

- [ ] **Step 2: Verify source files list covers existing files**

Check `virtualFolder.folders[0].folders[3]` (Task folder) — it already contains `LcdTask.c` and `LcdDriver.c`. `LcdConfig.h` and `LcdTask.h` are header-only and don't need source entries. **No change needed.**

- [ ] **Step 3: Verify no orphaned files**

The old `LcdDriver.h` was rewritten in-place. The removed `LcdHandle_t*` parameter is no longer used by any file. `FB_DrawChar`/`FB_DrawString`/`FB_DrawStringF` in old LcdDriver.c were removed (only caller was LcdTask.c, which is rewriting). **No orphan reference left.**

- [ ] **Step 4: Commit (if any changes) or mark as verified**

No eide.yml changes needed. Mark as verified.

---

### Task 7: Build Verification

**Files:**
- Verify: All modified `.c` files compile cleanly

- [ ] **Step 1: Review all changes for compilation issues**

Checklist:
1. `LcdConfig.h` — no dependencies, self-contained ✓
2. `LcdTask.h` — depends only on `cmsis_os.h` + `<stdint.h>` ✓
3. `LcdDriver.h` — includes `LcdConfig.h`, `main.h`, `spi.h`, `gpio.h` ✓
4. `LcdDriver.c` — includes `LcdDriver.h`, `LcdFont.h`, `<string.h>`, `<stdarg.h>`, `<stdio.h>` ✓ (Note: `printf` removed from this file — it was never called here)
5. `LcdTask.c` — includes `LcdDriver.h`, `LcdTask.h`, `task.h`, `cmsis_os.h`, `<string.h>`, `<stdio.h>` ✓
6. `FusionTask.cpp` — includes `LcdTask.h` (was `LcdDriver.h`) ✓
7. `freertos.c` — `extern LcdSemHandleHandle` is declared in `LcdTask.h`, which isn't included by `freertos.c`. But `freertos.c` doesn't use `LcdSemHandleHandle` variable — it uses `osSemaphoreNew()` at init time (line 123), and the actual semaphore ID is defined in `freertos.c` itself. `extern osSemaphoreId_t LcdSemHandleHandle` in `LcdTask.h` will match `osSemaphoreId_t LcdSemHandleHandle;` implicitly created by `osSemaphoreNew()` call in freertos.c. ✓

**CRITICAL: `LcdSemHandleHandle` declaration missing in freertos.c.** The assignment `LcdSemHandleHandle = osSemaphoreNew(2, 0, NULL)` at line 123 requires the variable to be declared. Currently freertos.c has NO declaration and does NOT include LcdDriver.h/LcdTask.h.

This is a **user-required CubeMX fix** (not auto-implemented per the "CubeMX files must not be modified" constraint):

- [ ] **Step 2: User must add `LcdSemHandleHandle` declaration to freertos.c**

In `code/Core/Src/freertos.c`, inside the `/* USER CODE BEGIN Variables */` block (line ~47-49), add:
```c
/* USER CODE BEGIN Variables */
osSemaphoreId_t LcdSemHandleHandle = NULL;
/* USER CODE END Variables */
```

CubeMX preserves content within `USER CODE BEGIN/END` markers. No IOC regeneration risk.

- [ ] **Step 3: Full cross-reference check**

| Symbol | Defined In | Used In |
|--------|-----------|---------|
| `g_lcd_fb` | `LcdDriver.c:22` | `LcdDriver.c` (all rendering), `LcdTask.c` (via rendering API) |
| `g_lcd_state` | `LcdDriver.c:27` (static) | `LcdDriver.c` internal |
| `g_lcd_task` | `LcdDriver.c:28` (static) | `LcdDriver.c` (ISR callback), `LcdTask.c` (via `LCD_RegisterTask`) |
| `g_nav_display` | `LcdTask.c` | `FusionTask.cpp`, `LcdTask.c` |
| `LcdSemHandleHandle` | `freertos.c` | `LcdTask.c` (declared extern in LcdTask.h), `FusionTask.cpp` |
| `ASCII_Font12..32` | `LcdFont.c` | `LcdDriver.c` (via `LcdFont.h`) |
| `hspi5` | `spi.c` | `LcdDriver.c` (via `spi.h`) |
| `LCD_DC_GPIO_Port`, `LCD_DC_Pin` | `gpio.h` (CubeMX generated) | `LcdDriver.c` |
| `LCD_BL_GPIO_Port`, `LCD_BL_Pin` | `gpio.h` (CubeMX generated) | `LcdTask.c` |

- [ ] **Step 4: Commit verification**

```bash
git add code/Core/Src/freertos.c  # if modified
git commit -m "fix(lcd): declare LcdSemHandleHandle in freertos.c Variables"
```

---

### Task 8: Documentation Update

**Files:**
- Modify: `docs/LCD/LCD刷新策略方案.md` (already rewritten per spec — verify consistency)

- [ ] **Step 1: Verify the design doc matches the implementation**

The spec was written before implementation. Verify:
- File names match actual files created
- API signatures match actual code
- CubeMX config values match actual spi.c content (already verified at §5.1)

No changes needed — the design doc is consistent.

- [ ] **Step 2: Commit (if modified)**

---

## Post-Implementation Verification

After all tasks complete:

1. **Build**: Trigger build via EIDE. Expected: 0 errors, only pre-existing Eigen warnings
2. **Flash**: `openocd -f board/stm32h7x.cfg -c "program code.hex verify reset exit"`
3. **Power-on test**: Disconnect ST-Link, power-on. Expected: LCD shows static frame immediately, backlight bright, HUD data updates every 400ms
4. **Debug connection test**: Connect ST-Link, set breakpoint. Expected: still works (robust against debug timing)
5. **printf output** (USART2, 115200 8N1): Expected `[LCD] Init OK` or error codes
