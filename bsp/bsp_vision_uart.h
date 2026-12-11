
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

/* 累计收到的原始字节数（诊断）：不涨 = 线上没有任何数据 */
uint32_t Vision_GetByteCount(void);

/* 累计 CRC 错误的帧数（诊断）：随字节数一起涨 = 收到数据但解析不对 */
uint32_t Vision_GetCrcErrCount(void);

/* 累计进入串口中断的次数（诊断）。
 * 和字节数一起看才能分清"线上没信号"还是"有信号但解不出来"：
 *   中断不涨          -> 相机侧根本没往 PD2 发东西（没进识别态 / TX 没接 / 线断）
 *   中断涨、字节不涨  -> 有电平跳变但每帧都错（波特率不对 / 电平不对 / 接了 TX 没接 RX） */
uint32_t Vision_GetIrqCount(void);

/* 中断里读到的错误标志位（bit0 PE 校验 bit1 FE 帧错 bit2 NE 噪声 bit3 ORE 溢出）。
 * 非 0 说明串口在报错，多半是波特率不匹配。 */
uint32_t Vision_GetErrMask(void);

/* 最近一次收到有效帧的时刻（HAL_GetTick 毫秒） */
uint32_t Vision_GetFrameTick(void);

/* 串口中断入口每进一次调一次（内部用，别在别处调） */
void Vision_IrqMark(void);

#endif /* BSP_VISION_UART_H_ */
