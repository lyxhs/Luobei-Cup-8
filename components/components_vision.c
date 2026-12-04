//
// 视觉数据（红绿灯 + 号码牌数字）的防抖与选路判断
//

#include "components_vision.h"
#include "bsp_vision_uart.h"
#include "app_config.h"

/* 每拍对应的毫秒数（本模块按 CFG_CTRL_HZ 的节拍被调用） */
#define VIS_TICK_MS   (1000U / (uint32_t)CFG_CTRL_HZ)

static uint8_t  s_raw_color = 0xFF;   /* 上一拍的原始颜色 */
static uint16_t s_color_ticks = 0;    /* 原始颜色已保持的拍数 */
static uint8_t  s_raw_digit = 0;      /* 上一拍的原始数字 */
static uint16_t s_digit_ticks = 0;    /* 原始数字已保持的拍数 */
static uint8_t  s_digit_latch = 0;    /* 已确认、等待取走的数字 */
static uint32_t s_last_frames = 0;    /* 上拍看到的帧计数 */
static uint16_t s_alive_ticks = 0;    /* 距上次收到帧过了多少拍 */

void Vision_Init(void) {
    s_raw_color = 0xFF;
    s_color_ticks = 0;
    s_raw_digit = 0;
    s_digit_ticks = 0;
    s_digit_latch = 0;
    s_last_frames = 0;
    s_alive_ticks = 0xFFFF;
}

void Vision_Update(void) {
    /* 颜色：只有"保持不变"超过阈值才算有效，防止一帧误识别就切状态 */
    uint8_t raw = Vision_GetColor();
    if (raw != s_raw_color) {
        s_raw_color = raw;
        s_color_ticks = 0;
    } else if (s_color_ticks < 0xFFFFU) {
        s_color_ticks++;
    }

    /* 数字：同样要求保持不变，确认后锁存一次 */
    uint8_t d = Vision_GetDigit();
    if (d != s_raw_digit) {
        s_raw_digit = d;
        s_digit_ticks = 0;
    } else if (s_digit_ticks < 0xFFFFU) {
        s_digit_ticks++;
    }
    if (s_raw_digit != 0U && s_digit_latch == 0U &&
        ((uint32_t)s_digit_ticks * VIS_TICK_MS) >= (uint32_t)CFG_VISION_DIGIT_STABLE_MS) {
        s_digit_latch = s_raw_digit;
    }

    /* 帧计数变化说明视觉还在发数据 */
    uint32_t f = Vision_GetFrameCount();
    if (f != s_last_frames) {
        s_last_frames = f;
        s_alive_ticks = 0;
    } else if (s_alive_ticks < 0xFFFFU) {
        s_alive_ticks++;
    }
}

VisionState_t Vision_Get(void) {
    VisionState_t st;

    st.color = VISION_COLOR_NONE;
    if (((uint32_t)s_color_ticks * VIS_TICK_MS) >= (uint32_t)CFG_VISION_COLOR_STABLE_MS) {
        if (s_raw_color <= 0x03U) {
            st.color = (VisionColor_t)s_raw_color;
        }
    }

    st.digit = s_digit_latch;
    st.color_ms = (uint16_t)((uint32_t)s_color_ticks * VIS_TICK_MS);
    st.frames = s_last_frames;
    st.alive = (((uint32_t)s_alive_ticks * VIS_TICK_MS) <= (uint32_t)CFG_VISION_ALIVE_MS) ? 1U : 0U;

    return st;
}

uint8_t Vision_TakeDigit(void) {
    uint8_t d = s_digit_latch;
    s_digit_latch = 0;
    return d;
}
