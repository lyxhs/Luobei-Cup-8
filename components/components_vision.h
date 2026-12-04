//
// 视觉数据（红绿灯 + 号码牌数字）的防抖与选路判断
//

#ifndef COMPONENTS_COMPONENTS_VISION_H
#define COMPONENTS_COMPONENTS_VISION_H

#include <stdint.h>

/* 颜色枚举，与交接包协议 0x22 帧一致：0=无 1=红 2=绿 3=黄 */
typedef enum {
    VISION_COLOR_NONE = 0,   /* 灭 / 还没收到 */
    VISION_COLOR_RED = 1,
    VISION_COLOR_GREEN = 2,
    VISION_COLOR_YELLOW = 3
} VisionColor_t;

/* 视觉状态快照，调用 Vision_Get() 一次取全部 */
typedef struct {
    VisionColor_t color;   /* 防抖后的颜色 */
    uint8_t  digit;        /* 已确认的数字 1~9，0 = 没有 */
    uint8_t  alive;        /* 1 = 最近 CFG_VISION_ALIVE_MS 内收到过帧 */
    uint16_t color_ms;     /* 当前颜色已保持了多久 ms */
    uint32_t frames;       /* 累计收到的帧数 */
} VisionState_t;

/* 清空状态，Motor_Init 里调一次 */
void Vision_Init(void);

/* 每拍调用一次（与 CFG_CTRL_HZ 同节拍） */
void Vision_Update(void);

/* 取当前状态 */
VisionState_t Vision_Get(void);

/* 取走一次已确认的数字，取走后清零（保证选路只做一次） */
uint8_t Vision_TakeDigit(void);

#endif //COMPONENTS_COMPONENTS_VISION_H
