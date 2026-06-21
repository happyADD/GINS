/**
 * @file    DebugLog.h
 * @brief   统一日志系统 —— 多级、分模块、编译时裁剪
 *
 * 使用方式:
 *   SENSOR_LOG(LOG_LVL_INFO,  "IMU frame rx: %u bytes", len);
 *   FUSION_LOG(LOG_LVL_ERROR, "KF divergence at step %u", step);
 *
 * 配置入口 (本文件):
 *   LOG_MASTER_ENABLE      — 全局开关 (0/1)
 *   LOG_LVL_<MODULE>       — 各模块日志等级阈值
 *
 * 等级定义:
 *   OFF=0  ERROR=1  WARN=2  INFO=3  DEBUG=4  TRACE=5
 *
 * 编译时剔除: 低于阈值的日志展开为 ((void)0), 零运行时开销。
 * 输出目标:   USART2 (复用 SensorTask.c 内 fputc 重定向)。
 */

#ifndef __DEBUG_LOG_H__
#define __DEBUG_LOG_H__

#include <stdio.h>
#include "cmsis_os.h"   /* osKernelGetTickCount() */

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 1. 等级定义                                                                */
/* ========================================================================== */
#define LOG_LVL_OFF    0
#define LOG_LVL_ERROR  1
#define LOG_LVL_WARN   2
#define LOG_LVL_INFO   3
#define LOG_LVL_DEBUG  4
#define LOG_LVL_TRACE  5

/* ========================================================================== */
/* 2. 全局开关 (0 = 静默全部模块, 1 = 正常)                                   */
/* ========================================================================== */
#define LOG_MASTER_ENABLE  0

/* ========================================================================== */
/* 3. 模块阈值 — 生产环境调低, 调试环境调高                                    */
/* ========================================================================== */
#define LOG_LVL_SENSOR     LOG_LVL_INFO
#define LOG_LVL_FUSION     LOG_LVL_INFO
#define LOG_LVL_LCD        LOG_LVL_WARN
#define LOG_LVL_LCDDRV     LOG_LVL_WARN
#define LOG_LVL_NAV        LOG_LVL_ERROR
#define LOG_LVL_SYSTEM     LOG_LVL_WARN

/* ========================================================================== */
/* 3b. 导航数据二进制流输出（LOG_MASTER_ENABLE=0 时启用）                       */
/*     协议: VOFA+ JustFloat — 14×float32 + 尾标记 {0x00,0x00,0x80,0x7f}        */
/* ========================================================================== */
#define NAV_STREAM_ENABLE    1    /* 0=禁用 1=日志关闭时输出二进制导航帧 */

/* ========================================================================== */
/* 4. 内部宏 — 用户代码不要直接使用                                            */
/* ========================================================================== */

/* 等级数字 → 单字符标记 */
#define _LOG_LVL_CHAR(l)  \
    ((l) == LOG_LVL_ERROR ? 'E' : \
     (l) == LOG_LVL_WARN  ? 'W' : \
     (l) == LOG_LVL_INFO  ? 'I' : \
     (l) == LOG_LVL_DEBUG ? 'D' : \
     (l) == LOG_LVL_TRACE ? 'T' : '?')

/* 条件编译: 仅当 (等级 <= 模块阈值) 且 (全局开关) 时才生成代码 */
#if LOG_MASTER_ENABLE
#define _LOG_OUTPUT(_lvl_char, _module_str, _fmt, ...)                      \
    do {                                                                     \
        printf("[%c][%s][%05lu] " _fmt "\r\n",                               \
               _lvl_char, _module_str,                                       \
               (unsigned long)osKernelGetTickCount(),                        \
               ##__VA_ARGS__);                                               \
    } while(0)
#else
#define _LOG_OUTPUT(_lvl_char, _module_str, _fmt, ...)  ((void)0)
#endif

#define _LOG_IF(_user_lvl, _module_lvl, _module_str, _fmt, ...)             \
    do {                                                                     \
        if ((_user_lvl) <= (_module_lvl)) {                                  \
            _LOG_OUTPUT(_LOG_LVL_CHAR(_user_lvl), _module_str,               \
                        _fmt, ##__VA_ARGS__);                                \
        }                                                                    \
    } while(0)

/* ========================================================================== */
/* 5. 模块日志宏 — 每个模块一个宏                                              */
/* ========================================================================== */

#define SENSOR_LOG(lvl, fmt, ...)  _LOG_IF(lvl, LOG_LVL_SENSOR,  "SENSOR",  fmt, ##__VA_ARGS__)
#define FUSION_LOG(lvl, fmt, ...)  _LOG_IF(lvl, LOG_LVL_FUSION,  "FUSION",  fmt, ##__VA_ARGS__)
#define LCD_LOG(lvl, fmt, ...)     _LOG_IF(lvl, LOG_LVL_LCD,     "LCD",     fmt, ##__VA_ARGS__)
#define LCDDRV_LOG(lvl, fmt, ...)  _LOG_IF(lvl, LOG_LVL_LCDDRV,  "LCDDRV",  fmt, ##__VA_ARGS__)
#define NAV_LOG(lvl, fmt, ...)     _LOG_IF(lvl, LOG_LVL_NAV,     "NAV",     fmt, ##__VA_ARGS__)
#define SYS_LOG(lvl, fmt, ...)     _LOG_IF(lvl, LOG_LVL_SYSTEM,  "SYSTEM",  fmt, ##__VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* __DEBUG_LOG_H__ */
