//
// Created by KoiAppler on 2026/11/27.
//
// 交接硬件组所建
// LoRa 遥控接收链路（车端）实现，见 bsp_rc_link.h 顶部说明
//

#include "bsp_rc_link.h"
#include "main.h"
#include "app_config.h"

/* LoRa 串口：串口号见 app_config.h 的 CFG_VISION_ON_UART5。
 *   串口 1 = U10：UART5，PC12=TX、PD2=RX
 *   串口 2 = H3 ：UART4，PC10=TX、PC11=RX */
#if CFG_VISION_ON_UART5
  #define RC_HANDLE    huart4
  #define RC_INSTANCE  UART4
  #define RC_IRQn      UART4_IRQn
#else
  #define RC_HANDLE    huart5
  #define RC_INSTANCE  UART5
  #define RC_IRQn      UART5_IRQn
#endif

extern UART_HandleTypeDef RC_HANDLE;

#define RC_FRAME_H0        0xAAu
#define RC_FRAME_H1        0x55u
#define RC_FRAME_MAX_DATA  16u     /* 与遥控端约定的 DATA 上限 */

#define RC_CMD_STICK       0x01u
#define RC_CMD_KEY         0x02u
#define RC_CMD_MODE        0x03u
#define RC_CMD_HEARTBEAT   0x10u

#define RC_LOST_MS         300u    /* 超过该时间无有效帧 = 失联 */
#define RC_STICK_TIMEOUT_MS 160u   /* 25 Hz 摇杆帧，心跳/按键不能续期 */
#define RC_KEY_TIMEOUT_MS  1300u   /* 遥控器每 1000ms 重发键值，摇杆帧不能续期 */
static uint32_t s_last_key_ms;
static uint32_t s_last_stick_ms, s_last_arm_ms;

static RcLinkData_t s_rc;
static uint8_t s_buf[RC_FRAME_MAX_DATA + 5u];  /* H0 H1 LEN CMD DATA CRC8 */
static uint8_t s_idx = 0;
static uint8_t s_need = 0;
static uint32_t s_last_frame_ms = 0;           /* 最后一次收到有效帧的时刻 */

volatile uint32_t Rc_Bytes_Val = 0;            /* 观测口：累计收到的原始字节数（含乱码），0=串口线上无任何信号 */

/* CRC8：多项式 0x07，初值 0，覆盖 LEN+CMD+DATA */
static uint8_t rc_crc8(const uint8_t *d, uint8_t n) {
    uint8_t c = 0;
    while (n--) {
        c ^= *d++;
        for (uint8_t i = 0; i < 8u; i++) {
            c = (c & 0x80u) ? (uint8_t)((c << 1) ^ 0x07u) : (uint8_t)(c << 1);
        }
    }
    return c;
}

/* 单帧处理：CRC 已通过，s_buf = H0 H1 LEN CMD DATA... CRC */
static void on_frame(void) {
    uint8_t len = s_buf[2];
    uint8_t cmd = s_buf[3];
    const uint8_t *d = &s_buf[4];

    switch (cmd) {
    case RC_CMD_STICK:
        if (len >= 6) {
            s_rc.vx = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
            s_rc.vy = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8));
            s_rc.w  = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8));
            s_rc.stick_fresh = 1u;
            s_rc.stick_frames++;
            s_last_stick_ms = HAL_GetTick();
        }
        if (len >= 8) {
            s_rc.arm = (int16_t)((uint16_t)d[6] | ((uint16_t)d[7] << 8));
            s_rc.arm_fresh = 1u;
            s_last_arm_ms = HAL_GetTick();
        }
        break;
    case RC_CMD_KEY:
        if (len >= 1) {
            s_rc.keys = d[0];
            s_rc.keys_fresh = 1u;
            s_rc.key_frames++;
#ifdef SERVO34_CALIBRATION
            uint8_t grip = d[0] & (CFG_SERVO4_KEY_CW | CFG_SERVO4_KEY_CCW);
            if (grip == CFG_SERVO4_KEY_CW || grip == CFG_SERVO4_KEY_CCW) {
                s_rc.gripper_key_frames++;
            }
#ifdef SERVO3_CALIBRATION
            uint8_t arm = d[0] & (CFG_SERVO3_KEY_CW | CFG_SERVO3_KEY_CCW);
            if (arm == CFG_SERVO3_KEY_CW || arm == CFG_SERVO3_KEY_CCW) {
                s_rc.arm_key_frames++;
            }
#endif
#endif
            s_last_key_ms = HAL_GetTick();
        }
        break;
    case RC_CMD_MODE:
        if (len >= 1 && d[0] <= RC_MODE_MANUAL) {
            s_rc.mode = d[0];
            s_rc.mode_seen = 1;
        }
        break;
    case RC_CMD_HEARTBEAT:
    default:
        break;
    }
    s_rc.frames++;
    s_rc.alive = 1;
    s_last_frame_ms = HAL_GetTick();
}

/* 收字节状态机：找帧头 → 读 LEN → 收满整帧校验 CRC */
static void feed(uint8_t b) {
    Rc_Bytes_Val++;
    if (s_idx == 0) {
        if (b == RC_FRAME_H0) s_buf[s_idx++] = b;
        return;
    }
    if (s_idx == 1) {
        if (b == RC_FRAME_H1) s_buf[s_idx++] = b;
        else s_idx = (b == RC_FRAME_H0) ? 1u : 0u;
        return;
    }
    if (s_idx == 2) {
        if (b > RC_FRAME_MAX_DATA) { s_idx = 0; return; }
        s_buf[s_idx++] = b;
        s_need = (uint8_t)(5u + b);   /* H0 H1 LEN CMD + DATA + CRC8 */
        return;
    }
    s_buf[s_idx++] = b;
    if (s_idx < s_need) return;

    uint8_t len = s_buf[2];
    if (rc_crc8(&s_buf[2], (uint8_t)(len + 2u)) == s_buf[s_need - 1u]) {
        on_frame();
    } else {
        s_rc.crc_err++;
    }
    s_idx = 0;
    s_need = 0;
}

void BSP_Rc_Init(void) {
    /* CubeMX 默认 921600，LoRa 模块固定 115200，这里重配 */
    RC_HANDLE.Init.BaudRate = 115200;
    (void)HAL_UART_Init(&RC_HANDLE);

    s_rc.vx = 0;
    s_rc.vy = 0;
    s_rc.w = 0;
    s_rc.arm = 0;
    s_rc.stick_fresh = s_rc.arm_fresh = 0;
    s_rc.stick_frames = 0;
    s_rc.keys = 0;
    s_rc.keys_fresh = 0;
    s_rc.key_frames = 0;
    s_rc.mode = RC_MODE_MANUAL;
    s_rc.mode_seen = 0;
    s_rc.alive = 0;
    s_rc.frames = 0;
    s_rc.crc_err = 0;
    s_idx = 0;
    s_need = 0;
    s_last_frame_ms = 0;

    /* 接收必须走中断：主循环一拍约 10ms，115200 下这段时间线上最多可到 100 字节，
       纯轮询每拍只取得到 1 字节，整帧永远拼不齐。 */
    __HAL_UART_CLEAR_OREFLAG(&RC_HANDLE);
    __HAL_UART_ENABLE_IT(&RC_HANDLE, UART_IT_RXNE);
    __HAL_UART_ENABLE_IT(&RC_HANDLE, UART_IT_ERR);   /* ORE 也要能进中断，否则溢出后停收 */
    HAL_NVIC_SetPriority(RC_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(RC_IRQn);
}

/* LoRa 串口接收中断：直接读 DR，不经过 HAL 状态机 */
void BSP_Rc_IrqHandler(void) {
    if (__HAL_UART_GET_FLAG(&RC_HANDLE, UART_FLAG_RXNE) != RESET) {
        feed((uint8_t)(RC_HANDLE.Instance->DR & 0xFFu));
    } else if (__HAL_UART_GET_FLAG(&RC_HANDLE, UART_FLAG_ORE) != RESET) {
        (void)RC_HANDLE.Instance->DR;   /* 读 SR 后读 DR 清 ORE */
    }
}

void BSP_Rc_Task(void) {
    /* 与串口中断互斥，避免清掉刚收到的按键。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    if (now - s_last_frame_ms > RC_LOST_MS) {
        s_rc.alive = 0;
        s_rc.mode_seen = 0;
    }
    if (!s_rc.alive || now - s_last_key_ms > RC_KEY_TIMEOUT_MS) {
        s_rc.keys = 0u;
        s_rc.keys_fresh = 0u;
    }
    if (!s_rc.alive || now - s_last_stick_ms > RC_STICK_TIMEOUT_MS) {
        s_rc.stick_fresh = 0;
        s_rc.vx = s_rc.vy = s_rc.w = 0;
    }
    if (!s_rc.alive || now - s_last_arm_ms > RC_STICK_TIMEOUT_MS) {
        s_rc.arm_fresh = 0;
        s_rc.arm = 0;
    }
    __set_PRIMASK(primask);
}

RcLinkData_t BSP_Rc_Get(void) {
    RcLinkData_t out;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    out = s_rc;                    /* 中断会改 s_rc，拷贝时关一下中断 */
    __set_PRIMASK(primask);
    return out;
}
