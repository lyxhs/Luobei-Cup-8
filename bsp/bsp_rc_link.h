//
// Created by KoiAppler on 2026/11/27.
//
// LoRa 遥控接收链路（车端）。协议与硬件组交接包 rclink.c 一致，收发两端通用
//
// 硬件：DX-LR32-433T22D 接 UART5（U10 LoRa 座，PC12=TX / PD2=RX），115200 8N1，模块 M0/M1 必须接 GND
// 帧格式：0xAA 0x55 | LEN | CMD | DATA | CRC8（多项式 0x07，初值 0，覆盖 LEN+CMD+DATA，小端）
// CMD：0x01 摇杆(int16 x,y,w,arm，±1000) 0x02 按键(u8) 0x03 模式(u8) 0x10 心跳
//
// 用法：BSP_Rc_Init() 上电调一次；主循环每拍调 BSP_Rc_Task()；BSP_Rc_Get() 取数据副本
//       接收走 UART5 中断（逐字节喂状态机），主循环只做失联检测。
//

#ifndef LUOBEI_CUP_8_BSP_RC_LINK_H
#define LUOBEI_CUP_8_BSP_RC_LINK_H

#include <stdint.h>

/* 遥控模式值（与遥控端约定一致） */
#define RC_MODE_STANDBY  0u     /* 待机：目标速度全零 */
#define RC_MODE_AUTO     1u     /* 自动：车上自主循迹 */
#define RC_MODE_MANUAL   2u     /* 手动：摇杆直接控车 */

typedef struct {
    int16_t vx;        /* 摇杆前后 -1000~+1000，+ 前进 */
    int16_t vy;        /* 摇杆左右 -1000~+1000，+ 左移 */
    int16_t w;         /* 摇杆转向 -1000~+1000，+ 左转 */
    int16_t arm;       /* 右摇杆上下 -1000~+1000，机械臂用（遥控端第 4 轴） */
    uint8_t stick_fresh;
    uint32_t stick_frames; /* 前三个摇杆轴的有效帧计数 */
    uint8_t arm_fresh;
    uint8_t keys;      /* 按键掩码 */
    uint8_t keys_fresh;
    uint32_t key_frames;  /* 仅真实按键帧递增，区分松键和链路超时 */
#ifdef SERVO34_CALIBRATION
    uint32_t gripper_key_frames; /* K3/K4 单键帧，含长按重发 */
#ifdef SERVO3_CALIBRATION
    uint32_t arm_key_frames;     /* K5/K6 单键帧，含长按重发 */
#endif
#endif
    uint8_t mode;      /* RC_MODE_x */
    uint8_t mode_seen; /* 1 = 遥控端发过模式帧（没发过时 mode 值不可信） */
    uint8_t alive;     /* 1 = 300ms 内收到过有效帧 */
    uint32_t frames;   /* 累计有效帧数 */
    uint32_t crc_err;  /* 累计 CRC 错误帧数 */
} RcLinkData_t;

extern volatile uint32_t Rc_Bytes_Val;   /* 观测口：累计收到的原始字节数，CubeMonitor 直接按名添加 */

/** @brief 初始化链路：UART5 重配为 115200 并清状态。上电调一次 */
void BSP_Rc_Init(void);

/** @brief 链路一拍：失联检测（300ms 无帧置 alive=0）。主循环每拍调用 */
void BSP_Rc_Task(void);

/** @brief UART5 接收中断服务，由 UART5_IRQHandler 调用 */
void BSP_Rc_IrqHandler(void);

/** @brief 取最新遥控数据副本（无帧时各字段保持最后一次值，alive 标识新鲜度） */
RcLinkData_t BSP_Rc_Get(void);

#endif //LUOBEI_CUP_8_BSP_RC_LINK_H
