# LCD 驱动文档

> STM32H743 + FreeRTOS, SPI5 驱动 ST7789 240×320 屏幕。  
> **状态：已验证** (2026-06-09)

---

## 1. 硬件连接

| 引脚 | 网络 | 功能 |
|------|------|------|
| PK0 | SPI5_SCK | 时钟 |
| PJ10 | SPI5_MOSI | 数据 |
| PH5 | SPI5_NSS | 硬件片选 (AF5) |
| PJ11 | LCD_DC | 数据/命令选择 (GPIO) |
| PH6 | LCD_BL | 背光 (GPIO, 高有效) |
| — | RESET | 未使用，依赖 ST7789 上电复位 |

## 2. 屏幕参数

| 参数 | 值 |
|------|-----|
| 驱动 IC | ST7789 |
| 分辨率 | 240 × 320 |
| 像素格式 | RGB565 (2 字节/像素) |
| 帧缓冲 | 240 × 320 × 2 = 153,600 字节 |

## 3. 文件清单

| 文件 | 作用 |
|------|------|
| `code/User/Inc/LcdDriver.h` | `LcdHandle_t`、`NavDisplayData_t`、颜色宏、FB API、`LCD_*` 声明 |
| `code/User/Src/LcdDriver.c` | ST7789 初始化序列、`LCD_ShowChar/String`、`LCD_FillArea`、`LCD_UpdateFrameAsync`、FB 文本渲染 |
| `code/User/Src/LcdTask.c` | FreeRTOS 屏显任务、HUD 渲染 |
| `code/User/Inc/LcdFont.h` | 字库声明 |
| `code/User/Src/LcdFont.c` | ASCII 字库 `ASCII_1608_Table` (16×8)、`ASCII_2412_Table` (24×12) |
| `code/EIDE/.eide/eide.yml` | 构建配置，需包含上述 `.c` 文件 + `spi.c`/`dma.c`/`stm32h7xx_hal_spi.c` |

## 4. SPI5 配置

```c
hspi5.Init.Mode              = SPI_MODE_MASTER;
hspi5.Init.Direction         = SPI_DIRECTION_2LINES_TXONLY;
hspi5.Init.DataSize          = SPI_DATASIZE_8BIT;
hspi5.Init.CLKPolarity       = SPI_POLARITY_HIGH;
hspi5.Init.CLKPhase          = SPI_PHASE_2EDGE;
hspi5.Init.NSS               = SPI_NSS_HARD_OUTPUT;
hspi5.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
hspi5.Init.FirstBit          = SPI_FIRSTBIT_MSB;
hspi5.Init.NSSPMode          = SPI_NSS_PULSE_DISABLE;
```

- CS 由 SPI 硬件 NSS (PH5) 自动管理，**无需软件控制**
- DC 通过 GPIO 直写 BSRR + `__DSB()` 确保在 NSS 拉低前稳定
- 分频 `/8` → ~25 MHz，ST7789 稳定工作
- `NSS_PULSE_DISABLE`：整个传输期间 NSS 保持低电平

## 5. FreeRTOS 配置

| 项目 | 值 |
|------|-----|
| 任务 | `StartLCDTask`, `osPriorityLow` (8) |
| 栈 | 1024 × 4 = 4096 字节 |
| 信号量 | `osSemaphoreNew(2, 1, ...)` — 计数信号量，初值 1（验证用，对接导航后改为 0） |
| 堆 | `configTOTAL_HEAP_SIZE = 262144` (256KB) |



## 6. 内存布局

| 对象 | 大小 | 位置 |
|------|------|------|
| `g_frame_buffer` | 153,600 B | AXI SRAM (0x24000000) |
| `ucHeap` | 262,144 B | AXI SRAM |
| 任务栈/TCB/队列 | ≈ 20 KB | DTCM (0x20000000) |

- 帧缓冲在 AXI SRAM 带 Cache 区域，DMA 发送前调用 `SCB_CleanDCache_by_Addr`

## 7. ST7789 初始化序列

按 ST7789 标准手册 + 供应商推荐参数：
1. Sleep Out (0x11) → 等 120ms
2. MADCTL (0x36) → 0x00（竖屏，从左到右，从上到下）
3. COLMOD (0x3A) → 0x05 (RGB565)
4. 电压/伽马配置 (0xB2, 0xB7, 0xBB, 0xC0-C6, 0xD0, 0xE0, 0xE1)
5. INVON (0x21)
6. DISPON (0x29)

## 8. 字库与字符渲染

### 8.1 字库格式

供应商原始字库（`lcd_fonts.c`），通过 `pFONT` 结构体描述：

| 字体 | 宽×高 | 字节/字 | 数组名 |
|------|--------|---------|--------|
| 16×8 | 8×16 | 16 | `ASCII_1608_Table` |
| 24×12 | 12×24 | 48 | `ASCII_2412_Table` |

- **行优先存储**：16×8 每行 1 字节，24×12 每行 2 字节
- 每字节内 **LSB = 左端像素**（bit 0 先显示）

### 8.2 渲染逻辑（`LCD_ShowChar`）

完全匹配供应商参考实现 `lcd_spi_200.c: LCD_DisplayChar`：

```
for idx in 0..Sizes-1:           // 遍历所有字库字节
    bits = table[offset + idx]
    for bit in 0..7:              // LSB first
        row_buf[i] = (bits & 0x01) ? fg : bg
        bits >>= 1
        if ++w == Width: break    // 每行 Width 像素后换行
设置 CASET/RASET 地址窗口
HAL_SPI_Transmit(row_buf, i*2)   // 阻塞发送
```

关键：**LSB 优先 + 逐字节顺序填充 = 行优先输出**。

## 9. 核心 API

| 函数 | 说明 |
|------|------|
| `LCD_Init(lcd, hspi)` | 硬件初始化 |
| `LCD_SetDirection(lcd, dir)` | 设置方向 (MADCTL) |
| `LCD_Clear(lcd, color)` | 全屏填充 |
| `LCD_FillArea(lcd, xs, ys, xe, ye, color)` | 区域填充（阻塞） |
| `LCD_ShowChar(lcd, x, y, ch, fg, bg, size)` | 绘制单个字符（阻塞，含整字地址窗口 + 批量 SPI） |
| `LCD_ShowString(lcd, x, y, str, fg, bg, size)` | 字符串 |
| `LCD_UpdateFrameAsync(lcd, fb)` | DMA 异步全帧刷新（非阻塞） |

## 10. 导航模块对接

导航任务（FusionTask）写入全局变量即可触发 LCD 刷新：

```c
#include "LcdDriver.h"

// 在解算循环中：
g_nav_display.roll      = nav.roll;
g_nav_display.pitch     = nav.pitch;
g_nav_display.yaw       = nav.yaw;
g_nav_display.latitude  = nav.latitude;
// ... 其他字段 ...
osSemaphoreRelease(LcdSemHandleHandle);  // 唤醒 LcdTask
```

`NavDisplayData_t` 字段定义见 `LcdDriver.h:53-63`。

## 11. 附录：开发过程中解决的问题

| 问题 | 原因 | 解决 |
|------|------|------|
| 编译报错帧缓冲放不下 | `ucHeap` 512KB 占满 AXI SRAM | `configTOTAL_HEAP_SIZE` → 256KB |
| HardFault | `LcdTask` 栈仅 512 字节 | → 4096 字节 |
| 雪花屏/无显示 | SPI 100MHz 太快 | 分频 `/8` (25MHz) |
| 仅刷新 240 行 | CASET/RASET 参数拆成两个 CSX 帧 | 合并为一次 `LCD_WriteDataBulk(buf, 4)` |
| 字符乱码/镜像/半字 | 位序错误 (MSB-first vs LSB-first) | 匹配参考实现 LSB-first + 行优先 buffer |
| CS 软件→硬件切换 | PH5 改为 SPI5_NSS (AF5) | 移除所有 `CS_L/CS_H`，DC 用 BSRR+DSB |
