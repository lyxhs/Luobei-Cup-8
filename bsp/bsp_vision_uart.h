
#ifndef BSP_VISION_UART_H_
#define BSP_VISION_UART_H_

#include <stdint.h>

/* 收发协议（双向同一套帧）：
 *
 *   板子 -> 视觉  start ： AA 55 01 21 01 D7
 *   视觉 -> 板子  红绿灯： AA 55 01 22 xx CRC   (xx: 00无 01红 02绿 03黄)
 *   视觉 -> 板子  路线  ： AA 55 01 23 xx CRC   (xx: 01/02/03，未识别 00)
 *
 * CRC8：poly 0x07、初值 0x00，只算 LEN+CMD+DATA，不含帧头。
 * start 帧由 Vision_Task() 按 CFG_VISION_START_PERIOD_MS 周期反复发，
 * 视觉端收到 CMD 0x21 + DATA 0x01 即开始识别。
 */

/* 启动串口接收（在 Motor_Init 里调一次） */
void VisionUart_Init(void);

/* 每拍调一次：按周期向视觉发 start 帧。
 * 用直接写 DR 的方式发送，不走 HAL_UART_Transmit —— 后者会占 huart->Lock，
 * 恰好有字节进来时 HAL_UART_Receive_IT 拿不到锁，接收会静默停摆。 */
void Vision_Task(void);

/* 累计发出的 start 帧数（诊断：不涨 = TX 没接 / 串口没起来） */
uint32_t Vision_GetStartCount(void);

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
