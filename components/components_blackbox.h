//
// 离线黑匣子：车在跑的时候把关键量存进 RAM，停稳后一次性打印出来。
// 车动起来以后接不了 ST-Link，靠这段历史数据定位问题。
//

#ifndef COMPONENTS_BLACKBOX_H
#define COMPONENTS_BLACKBOX_H

#include <stdint.h>

/* 100Hz 采样，2400 帧 = 24 秒，够跑完一次分岔到汇合 */
#define BB_CAP      2400

typedef struct {
    uint16_t ms;      /* 开始记录后经过的毫秒 */
    uint8_t  bits;    /* 5 路灰度原始位，bit0 = 最右 S1 */
    int8_t   w10;     /* 灰度加权偏移 ×10 */
    int8_t   wz10;    /* 角速度指令 ×10 rad/s */
    uint8_t  vx100;   /* 前进速度指令 ×100 m/s */
    uint8_t  phase;   /* 任务阶段 Task_Phase_Val */
    uint8_t  state;   /* 状态机 Task_State_Val */
} BbFrame_t;

/* 供 ST-Link 直接查看：g_bb[0..g_bb_cnt-1] 就是整段历史 */
extern BbFrame_t g_bb[BB_CAP];
extern volatile uint16_t g_bb_cnt;

void BB_Reset(void);
void BB_Push(uint8_t bits, float weight, float vx, float wz, uint8_t phase, uint8_t state);

/* 把整段历史按 CSV 打印到视觉串口（UART5 的 PC12），返回打印的帧数。
 * 阻塞发送，约每 1000 帧 2 秒，只能在车停稳后调用。 */
int BB_Dump(void);

#endif //COMPONENTS_BLACKBOX_H
