
#ifndef BSP_VISION_UART_H_
#define BSP_VISION_UART_H_

#include <stdint.h>

/* 启动串口接收（在 Motor_Init 里调一次） */
void VisionUart_Init(void);

/* 取最新红绿灯：1=红 2=绿 3=黄 0=灭 0xFF=还没收到 */
int Vision_GetColor(void);

/* 取最新路线号：1~3，0 表示没认出来 */
int Vision_GetDigit(void);

/* 最近一次心跳序号（0~255 循环），仅用于台架观察 */
uint8_t Vision_GetHeartbeat(void);

/* 累计收到的有效帧数，用来判断视觉是否还在发数据 */
uint32_t Vision_GetFrameCount(void);

/* 最近一次收到有效帧的时刻（HAL_GetTick 毫秒） */
uint32_t Vision_GetFrameTick(void);

#endif /* BSP_VISION_UART_H_ */
