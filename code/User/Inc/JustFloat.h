/**
 * @file    JustFloat.h
 * @brief   VOFA+ JustFloat 协议 — 导航数据帧打包 + USART2 直接发送
 *
 * 协议: 小端 float32 数组 + 尾部标记 {0x00,0x00,0x80,0x7f} (float +inf)
 * VOFA+ 自动检测通道数 = 数据字节数 / 4
 *
 * 帧格式 (60 字节, 14 通道):
 *   ┌─────────────────────┬──────┬─────────────────────┐
 *   │ [0..55]             │ 56B  │ 14 × float32 (LE)   │
 *   │ [56..59]            │ 4B   │ tail: 0x00 0x00 0x80 0x7f │
 *   └─────────────────────┴──────┴─────────────────────┘
 *
 * 通道映射:
 *   CH 0: roll       CH 5: longitude  CH 10: std_pos
 *   CH 1: pitch      CH 6: altitude   CH 11: gps_valid  (0.0/1.0)
 *   CH 2: yaw        CH 7: ve         CH 12: imu_rate
 *   CH 3: latitude   CH 8: vn         CH 13: pps_count
 *   CH 4: longitude  CH 9: vu
 */

#pragma once
#include "LcdTask.h"         /* NavDisplayData_t */
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32h7xx.h"       /* USART2 寄存器定义 */

#ifdef __cplusplus
}
#endif

/* 14 通道 float32 + 4 字节尾部标记 */
#define NAV_STREAM_CHANNELS  14
#define NAV_FRAME_BYTES      (NAV_STREAM_CHANNELS * sizeof(float) + 4U)

/* ========================================================================== */
/* 打包: NavDisplayData_t → 60 字节 JustFloat 帧                               */
/* ========================================================================== */
inline void NavToFrame(const NavDisplayData_t* d, uint8_t out[NAV_FRAME_BYTES])
{
    size_t pos = 0;

    auto put_f32 = [&](float v) {
        memcpy(out + pos, &v, sizeof(float));
        pos += sizeof(float);
    };

    put_f32(d->roll);
    put_f32(d->pitch);
    put_f32(d->yaw);
    put_f32((float)d->latitude);    /* f64 → f32 */
    put_f32((float)d->longitude);
    put_f32(d->altitude);
    put_f32(d->ve);
    put_f32(d->vn);
    put_f32(d->vu);
    put_f32(d->std_att);
    put_f32(d->std_pos);
    put_f32(d->gps_valid ? 1.0f : 0.0f);  /* u8 → f32 */
    put_f32((float)d->imu_rate);          /* u16 → f32 */
    put_f32((float)d->pps_count);         /* u32 → f32 */

    /* JustFloat 尾部标记: 小端 {0x00,0x00,0x80,0x7f} = float +inf (0x7F800000) */
    out[pos++] = 0x00;
    out[pos++] = 0x00;
    out[pos++] = 0x80;
    out[pos++] = 0x7f;
}

/* ========================================================================== */
/* 发送: 直接写 USART2->TDR（阻塞，无 HAL，不独占 USART2）                       */
/* ========================================================================== */
inline void JustFloatSend(const uint8_t* data, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        /* 等待发送数据寄存器空 (TXE = bit 7) */
        while ((USART2->ISR & (1U << 7)) == 0) { }
        USART2->TDR = data[i];
    }
}
