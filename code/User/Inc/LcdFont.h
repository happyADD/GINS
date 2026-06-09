#ifndef __LCD_FONT_H
#define __LCD_FONT_H
#include "cmsis_os.h"
// 行优先字体：16x8 = 16 字节/字符，24x12 = 48 字节/字符
extern const unsigned char ASCII_1608_Table[95 * 16];
extern const unsigned char ASCII_2412_Table[95 * 48];

#endif
