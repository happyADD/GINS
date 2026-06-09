# LCD 异步刷新策略方案

> 目标：在 STM32H743 + FreeRTOS 平台上实现非阻塞、不影响导航解算实时性的 LCD SPI5 屏幕刷新。  
> **状态：已实现** (2026-06-09)

---

## 实现文件清单

| 文件 | 作用 |
|------|------|
| `code/User/Inc/LcdDriver.h` | LCD 驱动头文件：物理参数、颜色、`LcdHandle_t`、`NavDisplayData_t`、FB 像素操作 API |
| `code/User/Src/LcdDriver.c` | ST7789 驱动实现：初始化序列、CS/DC 原子操作、画点/填充/清屏/字符/图片/异步 DMA 刷新 + FB 文本渲染 |
| `code/User/Src/LcdTask.c` | FreeRTOS 最低优先级屏显任务：帧缓冲分配、信号量等待、HUD 渲染、DMA 回调接管 |
| `code/User/Inc/LcdFont.h` | ASCII 字库声明 (`ascii_1608[95][16]`, `ascii_2412[95][36]`) |
| `code/User/Src/LcdFont.c` | ASCII 字库数据（95 个可打印字符的点阵位图） |
| `code/Core/Inc/main.h` | CubeMX 定义 `LCD_DC_Pin`(PJ11), `LCD_CS_Pin`(PH5), `LCD_BL_Pin`(PH6) |
| `code/Core/Src/gpio.c` | CubeMX 自动初始化 LCD 控制引脚为推挽输出 |
| `code/Core/Src/spi.c` | CubeMX 自动配置 SPI5 (PK0/PJ10) TX Only + DMA |
| `code/Core/Src/freertos.c` | 创建 `LcdSemHandleHandle` 信号量 + LCD 任务线程 (`osPriorityLow`) |

---

## 目录

1. [硬件环境确认](#1-硬件环境确认)
2. [核心挑战：H7 D-Cache 一致性问题](#2-核心挑战h7-d-cache-一致性问题)
3. [总体架构：三层分离模型](#3-总体架构三层分离模型)
4. [Phase 1：LCD 底层驱动封装](#4-phase-1lcd-底层驱动封装)
5. [Phase 2：显存管理与 Cache 策略](#5-phase-2显存管理与-cache-策略)
6. [Phase 3：FreeRTOS 屏显任务](#6-phase-3freertos-屏显任务)
7. [Phase 4：与导航任务的集成接口](#7-phase-4与导航任务的集成接口)
8. [内存与时序预算](#8-内存与时序预算)
9. [文件清单与 CubeMX 兼容性](#9-文件清单与-cubemx-兼容性)
10. [附录：关键技术细节速查](#10-附录关键技术细节速查)

---

## 1. 硬件环境确认

### 1.1 SPI5 外设（已由 CubeMX 配置）

| 项目 | 配置 | 位置 |
|------|------|------|
| SCK | PK0, AF5 | `spi.c:99` |
| MOSI | PJ10, AF5 | `spi.c:100` |
| 模式 | Master, TX Only | `spi.c:42-43` |
| 数据位宽 | 8-bit | `spi.c:44` |
| 时钟极性/相位 | CPOL=High, CPHA=2Edge | `spi.c:45-46` |
| 波特率分频 | /2（最快） | `spi.c:48` |
| NSS | 软件管理 | `spi.c:47` |
| DMA TX | `DMA_REQUEST_SPI5_TX` | `spi.c:119` |
| IRQ | 优先级 5 | `spi.c:136` |
| FIFO | Threshold=1 | `spi.c:55` |

### 1.2 LCD 控制引脚（需在 CubeMX 中额外配置为 GPIO Output）

| 引脚 | 功能 | 建议 GPIO |
|------|------|----------|
| CS | 片选（软件控制） | PH5 |
| DC | 数据/命令选择 | PJ11 |
| RES | 复位 | 无此功能 |
| BL | 背光（可选 PWM） | PH6 |

> 引脚分配确认后在 CubeMX 中设置为 `GPIO_Output`，初始化代码由 CubeMX 自动生成。

### 1.3 目标屏幕参数

| 参数 | 值 |
|------|-----|
| 驱动 IC | ST7789（根据 `lcd_spi_169.c` 初始序列判断） |
| 分辨率 | 240 × 280（1.69" 圆角屏） |
| 像素格式 | RGB565（16-bit，每像素 2 字节） |
| 全屏帧大小 | 240 × 280 × 2 = **131,040 字节（≈128KB）** |

---

## 2. 核心挑战：H7 D-Cache 一致性问题

### 2.1 问题场景

```
CPU 写入显存 → 数据暂留在 D-Cache（未刷入物理 RAM）
                     ↓
DMA 从物理 RAM 读取 → 读出旧数据/随机值 → 屏幕花屏/条纹
```

STM32H743 的 Cortex-M7 核心带有 **32KB D-Cache**（数据缓存，在 AXI SRAM 域）。当显存缓冲区分配在启用了 Cache 的内存域（D1 域的 AXI SRAM `0x24000000`）时，CPU 对缓冲区的写入可能滞留在 Cache 中，DMA 从物理 RAM 读到的不是最新数据。

### 2.2 解决方案

**方案 A：DTCM 放置（推荐，最简单）**

利用 H7 的 **DTCM RAM（0x20000000，128KB）**，这块内存紧耦合 CPU 核心，**天然不带 Cache**，CPU 和 DMA 看到的数据永远一致。

```c
// 通过 __attribute__ 将帧缓冲强制放入 DTCM
__attribute__((section(".RAM_D1"))) 
uint8_t g_lcd_frame[240 * 280 * 2];  // ≈128KB
```

**适用性分析**：
- DTCM 总容量 128KB，全屏帧 131KB，**单帧刚好超出**。
- **对策**：可缩减分辨率（如 240×240 ≈115KB）或分块传输（见下文方案 B）。

**方案 B：MPU 配置 + Cache 维护（适用于大分辨率）**

若必须使用完整 240×280 分辨率，分块传输可解决：

```c
#define LCD_CHUNK_LINES   64  // 每次传送 64 行
#define LCD_CHUNK_SIZE    (LCD_WIDTH * LCD_CHUNK_LINES * LCD_PIXEL_SIZE)

__attribute__((section(".ram_dtcm"))) 
static uint8_t g_chunk_buffer[LCD_CHUNK_SIZE];  // 30KB，放入 DTCM

void LCD_RefreshChunked(LcdHandle_t* lcd) {
    for (uint16_t y = 0; y < LCD_HEIGHT; y += LCD_CHUNK_LINES) {
        uint16_t lines = (y + LCD_CHUNK_LINES > LCD_HEIGHT) 
                         ? (LCD_HEIGHT - y) : LCD_CHUNK_LINES;
        // 从主帧缓冲（可在 AXI SRAM）拷贝到 DTCM chunk
        memcpy(g_chunk_buffer, &g_full_frame[y * LCD_WIDTH * 2], 
               lines * LCD_WIDTH * 2);
        SCB_CleanDCache_by_Addr((uint32_t*)g_chunk_buffer, 
                                 lines * LCD_WIDTH * 2);
        // 逐块 DMA 发送
        // ...
    }
}
```

**推荐**：若屏幕实际可用区域为 240×240（圆角屏有效区），用方案 A 即可。否则用方案 B 分块发送。

### 2.3 本项目推荐配置

| 策略 | 帧缓冲位置 | Cache 策略 | 适用场景 |
|------|-----------|-----------|---------|
| **主策略** | DTCM (0x20000000) | 天然无 Cache | 屏幕实际有效区 ≤ 128KB |

---

## 3. 总体架构：三层分离模型

```
┌─────────────────────────────────────────────────────────────┐
│ 硬件层（ISR）                                                │
│  SPI5 DMA TC 中断 → HAL_SPI_TxCpltCallback → 释放 CS，置空闲 │
└─────────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────────┐
│ 数据生产层（高优先级任务）                                    │
│  SensorTask / FusionTask → 写入全局显示数据结构              │
│  写完后置 g_lcd_need_refresh = 1，释放信号量唤醒屏显任务     │
│  绝不调用任何 LCD 驱动函数！                                  │
└──────────────────────────┬──────────────────────────────────┘
                           │ osSemaphoreRelease
┌──────────────────────────▼──────────────────────────────────┐
│ 数据消费层（最低优先级 LcdTask）                              │
│  osSemaphoreAcquire 等待唤醒                                 │
│  内存渲染（将导航数据转为像素）→ LCD_UpdateFrameAsync(DMA)   │
│  osDelay 控制最大帧率                                        │
└─────────────────────────────────────────────────────────────┘
```

**核心设计原则**：

1. **生产者-消费者解耦**：导航任务只管往内存里写数据，不碰 SPI 硬件
2. **异步 DMA**：`HAL_SPI_Transmit_DMA` 调用后立即返回，CPU 不在 SPI 上忙等
3. **非阻塞帧更新**：若上一次 DMA 还在传输中（`is_busy == 1`），直接丢弃本次更新请求
4. **最低优先级**：LcdTask 优先级设为 `osPriorityLow`（与 Idle 同级），确保只在 CPU 空闲时执行

---

## 4. Phase 1：LCD 底层驱动封装

### 4.1 文件规划

```
code/User/
├── Inc/
│   └── lcd_driver.h          # LCD 驱动头文件（句柄、颜色、API 声明）
└── Src/
    ├── lcd_driver.c          # LCD 驱动实现（初始化、画点、填充、字符、图片、异步刷新）
    ├── lcd_fonts.c           # 英文字体字模（已有，ascii_1608, ascii_2412）
    └── lcd_image.c           # 图片测试数组（已有）
```

### 4.2 头文件 `lcd_driver.h`

```c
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

#endif
```

### 4.3 实现要点 `lcd_driver.c`

**CS/DC 原子操作**：

```c
static inline void LCD_CS_L(LcdHandle_t* lcd) { 
    HAL_GPIO_WritePin(lcd->cs_port, lcd->cs_pin, GPIO_PIN_RESET); 
}
static inline void LCD_CS_H(LcdHandle_t* lcd) { 
    HAL_GPIO_WritePin(lcd->cs_port, lcd->cs_pin, GPIO_PIN_SET); 
}
static inline void LCD_DC_Cmd(LcdHandle_t* lcd) {
    HAL_GPIO_WritePin(lcd->dc_port, lcd->dc_pin, GPIO_PIN_RESET);
}
static inline void LCD_DC_Data(LcdHandle_t* lcd) {
    HAL_GPIO_WritePin(lcd->dc_port, lcd->dc_pin, GPIO_PIN_SET);
}
```

**异步帧刷新（核心）**：

```c
static LcdHandle_t* g_lcd_instance = NULL;  // 全局影子指针，供 ISR 回收 CS

void LCD_UpdateFrameAsync(LcdHandle_t* lcd, const uint8_t* frame_buffer) {
    if (lcd->is_busy) return;           // 上一次 DMA 未完成，丢弃本次
    
    lcd->is_busy = true;
    
    // 设置全屏视窗
    LCD_SetAddressWindow(lcd, 0, 0, lcd->width - 1, lcd->height - 1);
    
    // 进入数据流模式，锁定总线
    LCD_DC_Data(lcd);
    LCD_CS_L(lcd);
    
    // 启动 DMA 只发送（异步，立即返回）
    uint32_t total_bytes = lcd->width * lcd->height * LCD_PIXEL_SIZE;
    HAL_SPI_Transmit_DMA(lcd->hspi, (uint8_t*)frame_buffer, total_bytes);
}

void LCD_DMA_TxCpltCallback(SPI_HandleTypeDef* hspi) {
    if (g_lcd_instance && hspi->Instance == g_lcd_instance->hspi->Instance) {
        LCD_CS_H(g_lcd_instance);           // 释放片选
        g_lcd_instance->is_busy = false;    // 解锁状态机
    }
}
```

---

## 5. Phase 2：显存管理与 Cache 策略

### 5.1 帧缓冲声明与放置

**策略 A（推荐，执行时选择此策略）**：若有效显示区域 ≤ 240×240，使用 DTCM：

```c
// 在 lcd_task.c 文件顶部
#define FRAME_WIDTH   240
#define FRAME_HEIGHT  240
#define FRAME_BYTES   (FRAME_WIDTH * FRAME_HEIGHT * LCD_PIXEL_SIZE)

// 强制放入 DTCM（0x20000000），天然无 Cache
__attribute__((section(".RAM_D1"))) 
static uint8_t g_frame_buffer[FRAME_BYTES];
```

**策略 B**：全分辨率 240×280，使用 AXI SRAM + 显式 Cache 维护：

```c
// 主帧缓冲放在 AXI SRAM（0x24000000，512KB）
static uint8_t g_frame_buffer[240 * 280 * 2];  // ≈131KB

// 启动 DMA 前刷 Cache 到物理内存
void LCD_UpdateFrameAsync(LcdHandle_t* lcd, const uint8_t* buf) {
    // ...
    SCB_CleanDCache_by_Addr((uint32_t*)buf, total_bytes);  // ★ 关键
    HAL_SPI_Transmit_DMA(lcd->hspi, (uint8_t*)buf, total_bytes);
}
```

### 5.2 双缓冲（可选优化）--执行时不选择

若内存充裕（H7 AXI SRAM 有 512KB），可启用双缓冲，消除渲染和 DMA 的互斥：

```c
static uint8_t g_frame_a[FRAME_BYTES];
static uint8_t g_frame_b[FRAME_BYTES];
static uint8_t* g_frame_front  = g_frame_a;  // 当前显示用
static uint8_t* g_frame_back   = g_frame_b;  // 当前渲染用

void LCD_SwapBuffers(void) {
    uint8_t* tmp = g_frame_front;
    g_frame_front = g_frame_back;
    g_frame_back = tmp;
}
```

> 双缓冲增加 1 帧内存开销（~131KB），在 512KB AXI SRAM 下可行。是否需要由最终内存预算决定。

---

## 6. Phase 3：FreeRTOS 屏显任务

### 6.1 任务创建（已经在CubeMX中配置完成，无需操作）

在 `freertos.c` 的 `MX_FREERTOS_Init()` 中（`USER CODE BEGIN Init` 标记内）：

```c
/* USER CODE BEGIN Init */
// 创建 LCD 显存保护信号量（初始计数=0，二值语义）
LcdSemHandle = osSemaphoreNew(1, 0, NULL);

// 创建屏显任务（最低优先级）
osThreadDef(LcdTask, StartLcdTask, osPriorityLow, 0, 512);
LcdTaskHandle = osThreadCreate(osThread(LcdTask), NULL);
/* USER CODE END Init */
```

### 6.2 屏显任务实现

新建 `code/User/Src/lcd_task.c`：

```c
#include "lcd_driver.h"
#include "cmsis_os.h"

extern osSemaphoreId_t LcdSemHandle;
extern SPI_HandleTypeDef hspi5;

static LcdHandle_t g_lcd;

// ★ 帧缓冲 —— 根据分辨率选择放置位置
// 策略 A：DTCM（推荐，无 Cache 问题）
__attribute__((section(".RAM_D1"))) 
static uint8_t g_frame_buffer[240 * 240 * 2];

// 策略 B 备选：AXI SRAM
// static uint8_t g_frame_buffer[240 * 280 * 2];

void StartLcdTask(void* argument) {
    // 等待 SPI5 初始化完成后再驱动 LCD
    osDelay(100);
    
    // 绑定 GPIO 引脚（根据实际分配修改）
    g_lcd.hspi     = &hspi5;
    g_lcd.cs_port  = GPIOH;  g_lcd.cs_pin  = GPIO_PIN_5;
    g_lcd.dc_port  = GPIOJ;  g_lcd.dc_pin  = GPIO_PIN_2;
    g_lcd.res_port = GPIOI;  g_lcd.res_pin = GPIO_PIN_11;
    
    LCD_Init(&g_lcd, &hspi5);
    LCD_SetDirection(&g_lcd, LCD_DIR_HORIZONTAL);
    LCD_Clear(&g_lcd, LCD_COLOR_BLACK);
    
    for (;;) {
        // 1. 等待导航任务发出的刷新信号
        if (osSemaphoreAcquire(LcdSemHandle, 50) != osOK) {
            continue;  // 超时，无需刷新
        }
        
        // 2. 检查上一次 DMA 是否完成
        if (g_lcd.is_busy) {
            // DMA 还在忙，跳过本次（消费者丢帧策略）
            continue;
        }
        
        // 3. 内存渲染：将导航数据绘制到帧缓冲
        // --> 此函数由应用层提供，见 Phase 4
        RenderNavDisplay(g_frame_buffer, &g_nav_display_data);
        
        // 4. 异步 DMA 刷新（耗时 < 1μs，立即返回）
        LCD_UpdateFrameAsync(&g_lcd, g_frame_buffer);
    }
}
```

### 6.3 `HAL_SPI_TxCpltCallback` 接管

在 `stm32h7xx_it.c` 或 `main.c` 中（`USER CODE` 标记内）：

```c
/* USER CODE BEGIN 4 */
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi) {
    if (hspi->Instance == SPI5) {
        LCD_DMA_TxCpltCallback(hspi);
    }
}
/* USER CODE END 4 */
```

---

## 7. Phase 4：与导航任务的集成接口

### 7.1 显示数据共享结构

在 `lcd_driver.h` 或单独头文件中定义：

```c
typedef struct {
    float roll, pitch, yaw;      // 姿态角 (°)
    float latitude, longitude;   // 经纬度 (°)
    float altitude;              // 高度 (m)
    float ve, vn, vu;           // 速度 NEU (m/s)
    float std_att, std_pos;     // KF 标准差
    uint32_t gnss_status;       // GNSS 状态 (0=失锁, 1=2D, 2=3D, 3=DGNSS/Fix)
    uint32_t sensor_rate;       // IMU 数据率 (Hz)
} NavDisplayData_t;
```

### 7.2 导航任务侧（生产者）

在 `FusionTask` 中，每次 KF 更新后写入显示数据：

```c
extern NavDisplayData_t g_nav_display_data;
extern osSemaphoreId_t  LcdSemHandle;

static uint32_t lcd_update_counter = 0;

void FusionTask(void* argument) {
    for (;;) {
        // ... SINS 解算 + KF 更新 ...
        
        // 每 200ms（10Hz）触发一次 LCD 刷新
        if (++lcd_update_counter >= 20) {  // 假设 200Hz 主循环
            lcd_update_counter = 0;
            
            // 写入共享数据（单次赋值，无锁）
            g_nav_display_data.roll  = nav_.roll;
            g_nav_display_data.pitch = nav_.pitch;
            g_nav_display_data.yaw   = nav_.yaw;
            // ...
            
            // 释放信号量唤醒 LcdTask
            osSemaphoreRelease(LcdSemHandle);
        }
        
        osDelay(5);
    }
}
```

### 7.3 屏幕渲染函数示例

```c
// 在 lcd_task.c 中实现
void RenderNavDisplay(uint8_t* frame_buffer, NavDisplayData_t* data) {
    // 此处使用自定义像素级渲染，或引入轻量级 UI 库
    // 示例：通过 LCD_ShowString（非直接写 frame_buffer，需转接）
    
    // 更高效的做法：直接在 frame_buffer 上做像素级绘制
    // 清除旧内容
    memset(frame_buffer, 0, FRAME_BYTES);
    
    char line[32];
    snprintf(line, sizeof(line), "Roll: %6.2f", data->roll);
    DrawTextOnBuffer(frame_buffer, 10, 10, line, LCD_COLOR_GREEN, 16);
    
    snprintf(line, sizeof(line), "Pitch:%6.2f", data->pitch);
    DrawTextOnBuffer(frame_buffer, 10, 30, line, LCD_COLOR_GREEN, 16);
    
    // ...
}
```

### 7.4 渲染函数接口设计选项

| 方案 | 帧缓冲操作方式 | 优点 | 缺点 |
|------|--------------|------|------|
| **A. 直接像素写入** | 逐像素写入 `frame_buffer[y*WIDTH*2 + x*2]` | 最轻量，零依赖 | 需自己实现字模绘制、抗锯齿 |
| **B. 适配现有 lcd_driver.c** | 先画到逻辑层（模拟屏），再 memcpy | 复用 `LCD_ShowString` 等 | 多一次拷贝 |
| **C. 引入 LVGL** | LVGL 库直接渲染到 framebuffer | 功能全，有控件 | 增加 ROM/RAM 开销 ~50KB |

**执行时选择方案 A**，为本项目实现轻量级 `DrawTextOnBuffer` 函数（参考 `lcd_fonts.c` 字模，直接写 `frame_buffer`）。

---

## 8. 内存与时序预算

### 8.1 内存占用

| 对象 | 大小 | 位置 |
|------|------|------|
| 帧缓冲（240×240） | 115,200 B | DTCM |
| 帧缓冲（240×280） | 131,040 B | AXI SRAM |
| LcdHandle_t + 静态变量 | ~100 B | DTCM 或 AXI SRAM |
| 显示数据结构 | ~100 B | AXI SRAM |
| LcdTask 栈 | 512 B | FreeRTOS 堆 |
| **单帧方案合计** | **~116-132KB** | — |
| **双缓冲方案合计** | **~232-263KB** | — |

| 内存域 | 总容量 | 当前分配 | 剩余 |
|--------|--------|---------|------|
| DTCM (0x20000000) | 128 KB | FreeRTOS 栈/数据 + 帧缓冲 | 约 0-12 KB |
| AXI SRAM (0x24000000) | 512 KB | FreeRTOS 堆 512KB（但实际使用 <100KB） | 充裕 |
| Flash | 2 MB | 代码 + 常量 | 充裕 |

> **结论**：若使用 DTCM 放置帧缓冲，须将分辨率裁减至 240×240 或使用分块传输。若使用 AXI SRAM + Cache 维护，则无容量限制。

### 8.2 时序估算

| 操作 | 耗时 | 备注 |
|------|------|------|
| 全屏内存渲染（240×240） | ~1-5 ms | 取决于渲染复杂度 |
| `HAL_SPI_Transmit_DMA` 调用 | < 1 μs | 异步，仅设置 DMA 寄存器 |
| SPI DMA 实际传输（240×240×2） | ~2.3 ms | 80MHz / 8-bit /2分频 = 40Mbps |
| SPI DMA 实际传输（240×280×2） | ~2.62 ms | — |
| CPU 占用（任务上下文） | <1% | 仅内存渲染 + DMA 启动 |
| DMA 占用总线带宽 | <5% | DMA1 负责搬运 |

> LcdTask 和 DMA 都不会阻塞 100-200Hz 的导航解算。

### 8.3 帧率控制

```
最大帧率 = 1 / (渲染时间 + DMA传输时间 + 任务调度开销)
         ≈ 1 / (5ms + 2.6ms + 0.1ms)
         ≈ 130 fps
```

实际通过 `osDelay(50)` 限制在 **20 fps** 左右，避免不必要的功耗。

---

## 9. 文件清单与 CubeMX 兼容性（仅检查此部分是否完成，如果未完成，停止任务并告知）

### 9.1 新建文件（均已实现）

```
code/User/Inc/LcdDriver.h      # LCD 驱动头文件 + NavDisplayData_t + FB 像素 API
code/User/Src/LcdDriver.c      # ST7789 驱动实现 + FB 文本渲染函数
code/User/Src/LcdTask.c        # 屏显 FreeRTOS 任务 + HUD RenderNavDisplay + HAL_SPI_TxCpltCallback
code/User/Inc/LcdFont.h        # ASCII 字库声明
code/User/Src/LcdFont.c        # ASCII 16x8/24x12 字库数据
```

### 9.2 CubeMX 已配置的 GPIO

| 引脚 | 网络 | 功能 |
|------|------|------|
| PJ11 | `LCD_DC` | 数据/命令选择 |
| PH5  | `LCD_CS` | 片选 |
| PH6  | `LCD_BL` | 背光控制 |
| —    | RESET | 未使用（依赖 ST7789 上电复位） |

### 9.3 CubeMX 生成文件的修改（仅 USER CODE 标记内）

| 文件 | 修改内容 |
|------|----------|
| `Core/Src/freertos.c` | 创建 `LcdSemHandleHandle` 信号量 + LCD 任务线程 |
| 其他文件 | **无需修改**（`HAL_SPI_TxCpltCallback` 已在 `LcdTask.c` 中强定义，覆盖 `__weak` 默认） |

### 9.4 构建配置需添加

在 EIDE 的 `builder.params` 中增加源文件和头文件路径：

**源文件**：
- `code/User/Src/LcdDriver.c`
- `code/User/Src/LcdTask.c`
- `code/User/Src/LcdFont.c`

**头文件路径**（`incDirs` 已有 `../Math` 和 `../Math/Eigen`，确保 `code/User/Inc` 也在路径中）

---

## 10. 附录：关键技术细节速查

### 10.1 HAL_SPI_Transmit vs HAL_SPI_Transmit_DMA

| API | 行为 | 使用场景 |
|-----|------|---------|
| `HAL_SPI_Transmit` | 阻塞等待，直到所有字节发送完成 | 初始化序列（发送配置寄存器） |
| `HAL_SPI_Transmit_DMA` | 立即返回，DMA 后台发送 | 大批量像素数据 |

本项目中，LCD 初始化命令使用 `HAL_SPI_Transmit`，全屏帧刷新使用 `HAL_SPI_Transmit_DMA`。

### 10.2 为什么不用 Idle Hook

FreeRTOS 的 `vApplicationIdleHook` 有以下限制：

1. **不能阻塞**：内部不可调用 `osDelay`、`osSemaphoreAcquire` 等阻塞 API
2. **不能主动等待**：无法实现"有数据才刷新"的节能策略
3. **抢占不可控**：若某中优先级任务一直就绪，Idle 永不执行

独立最低优先级任务则无这些限制，更可控、更安全。

### 10.3 丢帧策略说明

```c
void LCD_UpdateFrameAsync(LcdHandle_t* lcd, const uint8_t* buf) {
    if (lcd->is_busy) return;  // ★ 只丢弃，不阻塞
    // ...
}
```

这是"**宁可丢帧，绝不卡顿**"的策略。在导航系统中：
- DMA 传输一帧约需 2.6ms
- 若 10Hz 触发展示（每 100ms 一次），DMA 永远不会 busy
- 仅在极端情况下（连续 2 帧间隔 < 2.6ms）才丢帧

### 10.4 色深与像素格式

ST7789 配置为 RGB565（`0x3A` → `0x05`），每个像素 2 字节：

```
[15:11] R5 | [10:5] G6 | [4:0] B5
```

SPI 发送顺序：**高字节在前**（MSB first），即 `{color >> 8, color & 0xFF}`。

### 10.5 SPI 时钟速度上限

H7 SPI5 在 AHB 总线上的最大时钟取决于内核时钟配置。当前分频 `/2`，若 `SPI5_CLK_SRC` = 200MHz，实际 SCLK = 100MHz，需确认 ST7789 最大 SPI 时钟（通常 ≤ 62.5MHz）。若不稳定，改分频为 `/4`（50MHz）或 `/8`（25MHz）。

### 10.6 MADCTL (0x36) 寄存器方向配置速查

| 方向 | 值 | 行列关系 |
|------|-----|---------|
| 竖屏 | `0x00` | 原始方向 |
| 横屏 | `0x70` | 行列交换 + Y 翻转 |
| 竖屏 180° | `0xC0` | X+Y 翻转 |
| 横屏 180° | `0xA0` | 行列交换 + X 翻转 |

具体值需根据屏幕安装方向和硬件走线微调。

---

## 附录 B：当前工程 FreeRTOS 关键配置速查

```
configTICK_RATE_HZ        = 1000    (1ms tick)
configMAX_PRIORITIES      = 56
configTOTAL_HEAP_SIZE     = 524288  (512KB, heap_4.c)
configUSE_IDLE_HOOK       = 0       (使用独立 LcdTask，不依赖 Idle Hook)
```

```
osPriorityLow             = 8       (CMSIS-RTOS V2 最低优先级)
osPriorityBelowNormal     = 16
osPriorityNormal          = 24
osPriorityAboveNormal     = 32
osPriorityRealtime        = 56      (FusionTask 用此优先级)
```
