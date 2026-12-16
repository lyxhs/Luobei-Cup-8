//
// Created by KoiAppler on 2026/12/6.
//
// 总线舵机驱动（众灵 ZP，ASCII 协议，USART2 半双工 PA2 → CN6）
//
// 指令格式：
//   #001P1500T0100!   1 号转到 P=1500，用 100ms（P：500~2500，模式 1 下 500=0°、2500=270°）
//   #001PMOD5!        设模式：1/2=270°正反转 3/4=180°正反转 5/6=定圈正反转 7/8=定时正反转
//   #001PVER!         读版本   #001PMOD! 读模式   #001PRAD! 读位置   #001PRTV! 读温度电压
//
// 用法：Servo_Init() 上电一次，主循环每拍 Servo_Task()；
//       动作指令进队列由 Task 发出，读类指令结果从 Servo_Get() 取。
//

#ifndef BSP_SERVO_H_
#define BSP_SERVO_H_

#include <stdint.h>

#define SERVO_ID_MAX            4       /* 总线上的舵机 ID 上限 */

/* SERVO 线是否有外部 10K 上拉到 3.3V：
   1 = 有，PA2 常开漏；0 = 没有，发送切推挽、空闲切输入上拉
   新板 R19 = 10K 上拉，默认按 1 处理 */
#ifndef SERVO_LINE_HAS_PULLUP
#define SERVO_LINE_HAS_PULLUP   1
#endif

#define SERVO_RX_TIMEOUT_MS     30u     /* 读类指令等回复 */
#define SERVO_TX_ECHO_MS        8u      /* 控制类指令只等回显过去 */
#define SERVO_MODE_SETTLE_MS    500u    /* PMOD 生效时间 */
#define SERVO_QUEUE_LEN         4u      /* 指令队列深度 */
#define SERVO_SPIN_T            9000u   /* 定圈圈数，代替手册的"无限"（实测 0000 = 0 圈） */
#define SERVO_SIGNED_SPIN_MODE  5u      /* 定圈模式，P=1500±speed */

/* 舵机状态，SWD Live Watch 展开看 */
typedef struct {
    uint8_t  online_mask;                   /* bit0~3 → ID1~4，1 = 在线 */
    uint8_t  mode_valid;                    /* 对应位 1 = mode[] 是读回来的 */
    uint8_t  pos_valid;                     /* 对应位 1 = pos[] 是读回来的 */
    uint8_t  mode[SERVO_ID_MAX];            /* 各 ID 模式，0 = 未知 */
    uint16_t pos[SERVO_ID_MAX];             /* 各 ID 位置 500~2500 */
    uint16_t volt_x10[SERVO_ID_MAX];        /* 各 ID 电压 ×10（79 = 7.9V） */
    uint16_t frames;                        /* 成功解析的回复帧数 */
    uint16_t timeouts;                      /* 读超时次数 */
    uint8_t  queue_len;                     /* 队列剩余条数 */
    uint8_t  last_err;                      /* 1=超时 2=队列满 3=发送失败 4=ID非法 */
} ServoState_t;

/* 复位舵机状态与总线，不产生动作 */
void Servo_Init(void);

/* 启动时独占总线。仅模式 1 下发送复位角，返回模式，0 表示通信失败。 */
uint8_t Servo_TryBootAngle(uint8_t id, float deg, uint16_t time_ms);
uint8_t Servo_ReadBootMode(uint8_t id);
/* 总线空闲时同步读取一次位置，0 表示没有有效回复。 */
uint16_t Servo_ReadPositionSync(uint8_t id);
/* 空闲时发送一个位置模式角度指令，返回底层串口发送结果。 */
int Servo_SendPositionAngleSync(uint8_t id, float deg, uint16_t time_ms);

/* 每拍传入当前按键方向。返回最近成功发送的方向，0 表示尚未启动或已发停转。 */
int Servo_UpdateKeySpin(uint8_t id, int dir, uint16_t speed, uint16_t turns, uint32_t resend_ms);

/* 主循环每拍调用，发队列指令、收回复，不阻塞 */
void Servo_Task(void);
uint8_t Servo_IsIdle(void);

/* 取状态快照 */
ServoState_t Servo_Get(void);

/* 动作指令：0 = 已入队，-1 = 参数非法或队列满 */

int Servo_SetPos(uint8_t id, uint16_t pos, uint16_t time_ms);   /* 位置 500~2500 */
int Servo_SetAngle(uint8_t id, float deg, uint16_t time_ms);    /* 角度 0~270，模式 1 */
int Servo_SetSpin(uint8_t id, int dir, uint16_t speed);         /* dir>0 正转、<0 反转，speed 1~500 */
int Servo_Stop(uint8_t id);                                     /* id=0 全部停 */
int Servo_SetMode(uint8_t id, uint8_t mode);                    /* 模式 1~8，会先回中 */
int Servo_SetId(uint8_t from, uint8_t to);                      /* 改 ID，总线上只能接一个 */

/* 读指令：0 = 已入队，结果稍后从 Servo_Get() 取 */
int Servo_ReadPos(uint8_t id);
int Servo_ReadMode(uint8_t id);
int Servo_ReadStatus(uint8_t id);                               /* 温度 + 电压 */

/* 原样透传一条指令（自带 '#' 和 '!'），调试用 */
int Servo_Raw(const char *cmd);

#endif /* BSP_SERVO_H_ */
