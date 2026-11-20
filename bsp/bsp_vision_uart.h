/**
 *
 *  Created by KoiAppler on 2026/11/20.
 *
 * ==== 通信协议 ====
 *   一帧 3 个字节：0xAA 数据 0x55
 *   颜色：0x01=红  0x02=黄  0x03=绿  0x00=灭
 *   数字：0x20 + 数字（如 0x22 = 数字 2）
 *
 * ==== 集成说明 ====
 *   1. huart1 改为 extern 声明（句柄定义在 Core/Src/main.c，
 *      CubeMX 本工程把外设初始化生成在 main.c 里，没有 usart.h）
 *   2. VisionUart_Init 里补了 NVIC 使能——CubeMX 只配了外设没勾中断，
 *      不开 NVIC 中断接收一个字节都收不到
 *   3. 补了 HAL_UART_ErrorCallback 重武装——串口出错（如溢出）后
 *      HAL 会停掉接收，不重开就永久失联（TASK7 踩过的同款坑）
 *
 * ==== 用法 ====
 *   1. Motor_Init 里调用一次 VisionUart_Init()
 *   2. 主循环里读 Vision_GetColor() / Vision_GetDigit()
 */
#ifndef BSP_VISION_UART_H_
#define BSP_VISION_UART_H_

#include <stdint.h>

/* 启动串口接收（在 Motor_Init 里调一次） */
void VisionUart_Init(void);

/* 取最新颜色：0x01红 0x02黄 0x03绿 0x00灭 0xFF还没收到 */
uint8_t Vision_GetColor(void);

/* 取最新数字：1~9，0 表示没认出来 */
uint8_t Vision_GetDigit(void);

#endif /* BSP_VISION_UART_H_ */
