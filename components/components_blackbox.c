//
// 离线黑匣子实现。输出口跟视觉共用一个串口，所以比赛时把 CFG_BB_ENABLE 改 0。
//

#include "components_blackbox.h"
#include "main.h"
#include "app_config.h"

#if CFG_VISION_ON_UART5
  #define BB_HANDLE huart5
#else
  #define BB_HANDLE huart4
#endif

extern UART_HandleTypeDef BB_HANDLE;

BbFrame_t g_bb[BB_CAP];
volatile uint16_t g_bb_cnt = 0;

static uint32_t s_start_ms = 0;
static char     s_line[64];
static uint8_t  s_n = 0;

static void bb_flush(void) {
    if (s_n == 0u) {
        return;
    }
    (void)HAL_UART_Transmit(&BB_HANDLE, (uint8_t *)s_line, s_n, 100);
    s_n = 0;
}

static void bb_ch(char c) {
    s_line[s_n++] = c;
    if (s_n >= 56u) {
        bb_flush();
    }
}

static void bb_str(const char *s) {
    while (*s != '\0') {
        bb_ch(*s++);
    }
}

static void bb_u16(uint16_t v) {
    char t[6];
    uint8_t i = 0;

    if (v == 0u) {
        bb_ch('0');
        return;
    }
    while (v != 0u && i < 6u) {
        t[i++] = (char)('0' + (v % 10u));
        v = (uint16_t)(v / 10u);
    }
    while (i > 0u) {
        bb_ch(t[--i]);
    }
}

static void bb_i8(int8_t v) {
    if (v < 0) {
        bb_ch('-');
        bb_u16((uint16_t)(-(int16_t)v));
    } else {
        bb_u16((uint16_t)v);
    }
}

void BB_Reset(void) {
    g_bb_cnt = 0;
    s_start_ms = HAL_GetTick();
}

/* 每控制拍调一次。写满就停，不覆盖，保留最早那段（发车后最容易出错） */
void BB_Push(uint8_t bits, float weight, float vx, float wz, uint8_t phase, uint8_t state) {
    BbFrame_t *f;
    float w = weight * 10.0f;
    float z = wz * 10.0f;
    float v = vx * 100.0f;

    if (g_bb_cnt >= BB_CAP) {
        return;
    }
    f = &g_bb[g_bb_cnt];
    f->ms = (uint16_t)(HAL_GetTick() - s_start_ms);
    f->bits = bits;
    f->w10 = (int8_t)((w > 127.0f) ? 127 : ((w < -127.0f) ? -127 : w));
    f->wz10 = (int8_t)((z > 127.0f) ? 127 : ((z < -127.0f) ? -127 : z));
    f->vx100 = (uint8_t)((v > 255.0f) ? 255 : ((v < 0.0f) ? 0 : v));
    f->phase = phase;
    f->state = state;
    g_bb_cnt++;
}

/* CSV：ms,bits,w10,wz10,vx100,phase,state */
int BB_Dump(void) {
    uint16_t i;

    bb_str("#ms,bits,w10,wz10,vx100,phase,state\r\n");
    for (i = 0; i < g_bb_cnt; i++) {
        const BbFrame_t *f = &g_bb[i];

        bb_u16(f->ms);
        bb_ch(',');
        bb_ch("0123456789ABCDEF"[(f->bits >> 4) & 0x0Fu]);
        bb_ch("0123456789ABCDEF"[f->bits & 0x0Fu]);
        bb_ch(',');
        bb_i8(f->w10);
        bb_ch(',');
        bb_i8(f->wz10);
        bb_ch(',');
        bb_u16(f->vx100);
        bb_ch(',');
        bb_u16(f->phase);
        bb_ch(',');
        bb_u16(f->state);
        bb_str("\r\n");
    }
    bb_str("#end\r\n");
    bb_flush();
    return (int)g_bb_cnt;
}
