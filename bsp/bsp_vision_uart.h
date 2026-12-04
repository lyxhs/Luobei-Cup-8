/**
 * 视觉串口（USART2 / H4，PA2=TX、PA3=RX，115200 8N1）
 *
 * ==== 通信协议（按硬件组交接包 05_通信协议模板.md）====
 *   帧格式：0xAA 0x55 LEN CMD DATA... CRC8
 *     LEN  = DATA 字节数（不含帧头/CRC）
 *     CRC8 = 多项式 0x07，初值 0x00，覆盖 LEN + CMD + DATA
 *   视觉 -> 主板：
 *     0x22  light ：1 字节，0=无 1=红 2=绿 3=黄
 *     0x23  route ：1 字节，号码牌路线 1~3
 *
 * ==== 接口 ====
 *   VisionUart_Init()        启动接收，Motor_Init 里调一次
 *   Vision_GetColor()        最新红绿灯：1红 2绿 3黄 0无 0xFF还没收到
 *   Vision_GetDigit()        最新路线号 1~3，0 表示还没认出来
 *   Vision_GetFrameCount()   累计有效帧数，用来判断视觉是否还在发
 *   Vision_GetFrameTick()    最近一帧的时刻（HAL_GetTick 毫秒）
 */
#ifndef BSP_VISION_UART_H_
#define BSP_VISION_UART_H_

#include <stdint.h>

/* 启动串口接收（在 Motor_Init 里调一次） */
void VisionUart_Init(void);

/* 取最新红绿灯：1=红 2=绿 3=黄 0=灭 0xFF=还没收到 */
uint8_t Vision_GetColor(void);

/* 取最新路线号：1~3，0 表示没认出来 */
uint8_t Vision_GetDigit(void);

/* 累计收到的有效帧数，用来判断视觉是否还在发数据 */
uint32_t Vision_GetFrameCount(void);

/* 最近一次收到有效帧的时刻（HAL_GetTick 毫秒） */
uint32_t Vision_GetFrameTick(void);

#endif /* BSP_VISION_UART_H_ */
