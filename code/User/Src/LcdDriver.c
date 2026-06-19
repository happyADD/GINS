#include "LcdDriver.h"
#include "LcdFont.h"
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

#define SPI_TO  100  // SPI 超时 ms

// 超时自动恢复
static LcdHandle_t *g_lcd = NULL;
static inline HAL_StatusTypeDef SPI_Tx(uint8_t *p, uint16_t n) {
    HAL_StatusTypeDef r = HAL_SPI_Transmit(g_lcd->hspi, p, n, SPI_TO);
    if (r != HAL_OK) { HAL_SPI_DeInit(g_lcd->hspi); HAL_SPI_Init(g_lcd->hspi); }
    return r;
}

// ============================================================================
// 底层原子操作（CS 由 SPI 硬件 NSS 自动管理）
// __DSB 确保 DC 写入在 NSS 拉低前已生效
// ============================================================================

static inline void DC_Cmd(void)
{
    g_lcd->dc_port->BSRR = (uint32_t)g_lcd->dc_pin << 16;
    __DSB();
}
static inline void DC_Data(void)
{
    g_lcd->dc_port->BSRR = (uint32_t)g_lcd->dc_pin;
    __DSB();
}

static void LCD_WriteCmd(uint8_t cmd)
{
    DC_Cmd();
    SPI_Tx(&cmd, 1);
}

static void LCD_WriteData8(uint8_t data)
{
    DC_Data();
    SPI_Tx(&data, 1);
}

static void LCD_WriteData16(uint16_t data)
{
    uint8_t buf[] = {(uint8_t)(data >> 8), (uint8_t)(data & 0xFF)};
    DC_Data();
    SPI_Tx(buf, 2);
}

static void LCD_WriteDataBulk(const uint8_t *data, uint32_t len)
{
    DC_Data();
    SPI_Tx((uint8_t *)data, (uint16_t)len);
}

// ============================================================================
// 设置显示视窗
// ============================================================================
static void LCD_SetAddressWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t buf[4];
    // CASET: 4 参数字节必须在同一 CSX 帧内
    LCD_WriteCmd(0x2A);
    buf[0] = (uint8_t)(x0 >> 8);
    buf[1] = (uint8_t)(x0 & 0xFF);
    buf[2] = (uint8_t)(x1 >> 8);
    buf[3] = (uint8_t)(x1 & 0xFF);
    LCD_WriteDataBulk(buf, 4);

    // RASET: 4 参数字节必须在同一 CSX 帧内
    LCD_WriteCmd(0x2B);
    buf[0] = (uint8_t)(y0 >> 8);
    buf[1] = (uint8_t)(y0 & 0xFF);
    buf[2] = (uint8_t)(y1 >> 8);
    buf[3] = (uint8_t)(y1 & 0xFF);
    LCD_WriteDataBulk(buf, 4);

    LCD_WriteCmd(0x2C);
}

// ============================================================================
// 硬件复位
// ============================================================================
static void LCD_HardReset(void)
{
    if (g_lcd->res_port == NULL || g_lcd->res_pin == 0)
        return;
    HAL_GPIO_WritePin(g_lcd->res_port, g_lcd->res_pin, GPIO_PIN_SET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(g_lcd->res_port, g_lcd->res_pin, GPIO_PIN_RESET);
    HAL_Delay(50);
    HAL_GPIO_WritePin(g_lcd->res_port, g_lcd->res_pin, GPIO_PIN_SET);
    HAL_Delay(120);
}

// ============================================================================
// ST7789 初始化序列
// ============================================================================
void LCD_Init(LcdHandle_t *lcd, SPI_HandleTypeDef *hspi)
{
    g_lcd = lcd;
    g_lcd->hspi = hspi;
    g_lcd->is_busy = false;

    LCD_HardReset();

    // ---------- ST7789 标准初始化 ----------
    LCD_WriteCmd(0x11); // Sleep Out
    HAL_Delay(120);

    LCD_WriteCmd(0x36); // MADCTL
    LCD_WriteData8(0x00);

    LCD_WriteCmd(0x3A); // COLMOD: RGB565
    LCD_WriteData8(0x05);

    LCD_WriteCmd(0xB2); // PORCTRL
    {
        uint8_t buf[] = {0x0C, 0x0C, 0x00, 0x33, 0x33};
        LCD_WriteDataBulk(buf, sizeof(buf));
    }

    LCD_WriteCmd(0xB7); // GCTRL
    LCD_WriteData8(0x35);

    LCD_WriteCmd(0xBB); // VCOMS
    LCD_WriteData8(0x19);

    LCD_WriteCmd(0xC0); // LCMCTRL
    LCD_WriteData8(0x2C);

    LCD_WriteCmd(0xC2); // VDVVRHEN
    LCD_WriteData8(0x01);

    LCD_WriteCmd(0xC3); // VRHS
    LCD_WriteData8(0x12);

    LCD_WriteCmd(0xC4); // VDVS
    LCD_WriteData8(0x20);

    LCD_WriteCmd(0xC6); // FRCTRL2: 60Hz
    LCD_WriteData8(0x0F);

    LCD_WriteCmd(0xD0); // PWCTRL1
    {
        uint8_t buf[] = {0xA4, 0xA1};
        LCD_WriteDataBulk(buf, sizeof(buf));
    }

    LCD_WriteCmd(0xE0); // PVGAMCTRL
    {
        uint8_t buf[] = {0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23};
        LCD_WriteDataBulk(buf, sizeof(buf));
    }

    LCD_WriteCmd(0xE1); // NVGAMCTRL
    {
        uint8_t buf[] = {0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F, 0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23};
        LCD_WriteDataBulk(buf, sizeof(buf));
    }

    LCD_WriteCmd(0x21); // INVON
    LCD_WriteCmd(0x29); // DISPON

    LCD_SetDirection(g_lcd, LCD_DIR_VERTICAL);
}

// ============================================================================
// 屏幕方向
// ============================================================================
void LCD_SetDirection(LcdHandle_t *lcd, LcdDirection_t dir)
{
    lcd->dir = dir;
    LCD_WriteCmd(0x36);

    switch (dir)
    {
    case LCD_DIR_VERTICAL:
        LCD_WriteData8(0x00);
        lcd->width  = LCD_WIDTH;
        lcd->height = LCD_HEIGHT;
        break;
    case LCD_DIR_HORIZONTAL:
        LCD_WriteData8(0x70);
        lcd->width = LCD_HEIGHT;
        lcd->height = LCD_WIDTH;
        break;
    case LCD_DIR_VERTICAL_180:
        LCD_WriteData8(0xC0);
        lcd->width = LCD_WIDTH;
        lcd->height = LCD_HEIGHT;
        break;
    case LCD_DIR_HORIZONTAL_180:
        LCD_WriteData8(0xA0);
        lcd->width = LCD_HEIGHT;
        lcd->height = LCD_WIDTH;
        break;
    }
}

// ============================================================================
// 区域填充（阻塞式）
// ============================================================================
void LCD_FillArea(LcdHandle_t *lcd, uint16_t xs, uint16_t ys, uint16_t xe, uint16_t ye, uint16_t color)
{
    if (xs >= lcd->width || ys >= lcd->height)
        return;
    if (xe >= lcd->width)
        xe = lcd->width - 1;
    if (ye >= lcd->height)
        ye = lcd->height - 1;

    uint32_t pixel_count = (uint32_t)(xe - xs + 1) * (ye - ys + 1);
    LCD_SetAddressWindow(xs, ys, xe, ye);

    uint8_t buf[400];
    uint16_t chunk = sizeof(buf) / 2;
    for (uint16_t i = 0; i < chunk; i++)
    {
        buf[2 * i] = (uint8_t)(color >> 8);
        buf[2 * i + 1] = (uint8_t)(color & 0xFF);
    }

    DC_Data();

    while (pixel_count > 0)
    {
        uint32_t n = (pixel_count > chunk) ? chunk : pixel_count;
        SPI_Tx(buf, (uint16_t)(n * 2));
        pixel_count -= n;
    }
}

void LCD_Clear(LcdHandle_t *lcd, uint16_t color)
{
    LCD_FillArea(lcd, 0, 0, lcd->width - 1, lcd->height - 1, color);
}

void LCD_DrawPoint(LcdHandle_t *lcd, uint16_t x, uint16_t y, uint16_t color)
{
    if (x >= lcd->width || y >= lcd->height)
        return;
    LCD_SetAddressWindow(x, y, x, y);
    LCD_WriteData16(color);
}

// ============================================================================
// 字符/字符串渲染（直接绘制到屏幕，阻塞式）
// ============================================================================
void LCD_ShowChar(LcdHandle_t *lcd, uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg, uint8_t size)
{
    if (x >= lcd->width || y >= lcd->height) return;
    if (ch < ' ' || ch > '~') return;

    const pFONT *font;
    switch (size) {
        case 12: font = &ASCII_Font12; break;
        case 16: font = &ASCII_Font16; break;
        case 20: font = &ASCII_Font20; break;
        case 24: font = &ASCII_Font24; break;
        case 32: font = &ASCII_Font32; break;
        default: return;
    }

    if (x + font->Width > lcd->width || y + font->Height > lcd->height) return;

    uint16_t offset = (uint16_t)(ch - ' ') * font->Sizes;

    // 参考 lcd_spi_200.c: LSB first, 逐字节填充行优先 buffer
    static uint8_t row_buf[2048];
    uint16_t i = 0, w_cnt = 0;

    for (uint16_t idx = 0; idx < font->Sizes; idx++)
    {
        uint8_t bits = font->pTable[offset + idx];
        for (uint8_t bit = 0; bit < 8; bit++)
        {
            uint16_t color = (bits & 0x01) ? fg : bg;
            row_buf[i * 2]     = (uint8_t)(color >> 8);
            row_buf[i * 2 + 1] = (uint8_t)(color & 0xFF);
            i++;
            bits >>= 1;
            if (++w_cnt == font->Width) { w_cnt = 0; break; }
        }
    }

    LCD_SetAddressWindow(x, y, x + font->Width - 1, y + font->Height - 1);
    DC_Data();
    SPI_Tx(row_buf, (uint16_t)(i * 2));
}

void LCD_ShowString(LcdHandle_t *lcd, uint16_t x, uint16_t y, const char *str,
                    uint16_t fg, uint16_t bg, uint8_t size)
{
    while (*str)
    {
        if (x + size / 2 > lcd->width)
        {
            x = 0;
            y += size;
        }
        if (y + size > lcd->height)
            break;
        LCD_ShowChar(lcd, x, y, *str, fg, bg, size);
        x += size / 2;
        str++;
    }
}

// ============================================================================
// 绘制图片
// ============================================================================
void LCD_DrawImage(LcdHandle_t *lcd, uint16_t x, uint16_t y,
                   uint16_t w, uint16_t h, const uint8_t *data)
{
    if (x + w > lcd->width || y + h > lcd->height)
        return;
    LCD_SetAddressWindow(x, y, x + w - 1, y + h - 1);
    LCD_WriteDataBulk(data, (uint32_t)w * h * LCD_PIXEL_SIZE);
}

// ============================================================================
// ★ 异步 DMA 全帧刷新（CS 由硬件 NSS 自动管理）
// ============================================================================
void LCD_UpdateFrameAsync(LcdHandle_t *lcd, const uint8_t *frame_buffer)
{
    if (lcd->is_busy)
        return;

    lcd->is_busy = true;

    uint32_t total_bytes = (uint32_t)lcd->width * lcd->height * LCD_PIXEL_SIZE;

    // 设置全屏视窗（所有参数必须合并到一个 CSX 帧内）
    uint8_t buf[4];
    LCD_WriteCmd(0x2A);
    buf[0] = 0;
    buf[1] = 0;
    buf[2] = (uint8_t)((lcd->width - 1) >> 8);
    buf[3] = (uint8_t)((lcd->width - 1) & 0xFF);
    LCD_WriteDataBulk(buf, 4);
    LCD_WriteCmd(0x2B);
    buf[0] = 0;
    buf[1] = 0;
    buf[2] = (uint8_t)((lcd->height - 1) >> 8);
    buf[3] = (uint8_t)((lcd->height - 1) & 0xFF);
    LCD_WriteDataBulk(buf, 4);
    LCD_WriteCmd(0x2C);

    // DC=1, 硬件 NSS 将在 HAL_SPI_Transmit_DMA 内自动拉低
    DC_Data();

    SCB_CleanDCache_by_Addr((uint32_t *)frame_buffer, total_bytes);

    HAL_SPI_Transmit_DMA(lcd->hspi, (uint8_t *)frame_buffer, total_bytes);
}

// ============================================================================
// DMA 发送完成回调（硬件 NSS 自动释放，只需清除忙标志）
// ============================================================================
void LCD_DMA_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (g_lcd != NULL && hspi->Instance == g_lcd->hspi->Instance)
    {
        g_lcd->is_busy = false;
    }
}

// ============================================================================
// 帧缓冲直接像素操作（供 LcdTask HUD 渲染使用）
// ============================================================================
void FB_DrawChar(uint8_t *fb, uint16_t fw, uint16_t fh,
                 uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg, uint8_t size)
{
    if (x >= fw || y >= fh)
        return;
    if (ch < ' ' || ch > '~')
        return;

    uint8_t bytes_per_char, char_w;
    const unsigned char *table;

    pFONT *font;
    switch (size)
    {
        case 12:
            font = &ASCII_Font12;
            break;
        case 16:
            font = &ASCII_Font16;
            break;
        case 20:
            font = &ASCII_Font20;
            break;
        case 24:
            font = &ASCII_Font24;
            break;
        case 32:
            font = &ASCII_Font32;
            break;
        default:
            font = &ASCII_Font32;
            break;
    }
    table = font->pTable;
    bytes_per_char = font->Sizes;
    char_w = font->Width;

    uint16_t offset = (uint16_t)(ch - ' ') * bytes_per_char;
    uint8_t row_bytes = bytes_per_char / size;

    for (uint8_t row = 0; row < size; row++)
    {
        for (uint8_t col = 0; col < char_w; col++)
        {
            uint16_t byte_idx = offset + (uint16_t)row * row_bytes + (col / 8);
            uint8_t bit_idx = 7 - (col & 7);
            uint8_t pixel = (table[byte_idx] >> bit_idx) & 0x01;
            FB_SetPixel(fb, fw, fh, x + col, y + row, pixel ? fg : bg);
        }
    }
}

void FB_DrawString(uint8_t *fb, uint16_t fw, uint16_t fh,
                   uint16_t x, uint16_t y, const char *str,
                   uint16_t fg, uint16_t bg, uint8_t size)
{
    uint8_t step = size / 2;
    while (*str)
    {
        if (x + step > fw)
        {
            x = 0;
            y += size;
        }
        if (y + size > fh)
            break;
        FB_DrawChar(fb, fw, fh, x, y, *str, fg, bg, size);
        x += step;
        str++;
    }
}

void FB_DrawStringF(uint8_t *fb, uint16_t fw, uint16_t fh,
                    uint16_t x, uint16_t y, uint16_t fg, uint16_t bg, uint8_t size,
                    const char *fmt, ...)
{
    char buf[64];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    FB_DrawString(fb, fw, fh, x, y, buf, fg, bg, size);
}
