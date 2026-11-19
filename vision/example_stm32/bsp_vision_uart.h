/**
 * @file    bsp_vision_uart.h
 * @brief   视觉串口接收（STM32 端）—— 接收视觉识别结果
 * @version 1.0.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * ===== 通信协议（和视觉程序约定）=====
 *   一帧 3 个字节：0xAA  数据  0x55
 *   颜色：0x01=红  0x02=黄  0x03=绿  0x00=灭
 *   数字：0x20 + 数字（如 0x22 = 数字 2）
 *
 * ===== 用法 =====
 *   1. 把本文件和 .c 拷进电控工程的 bsp/ 目录
 *   2. main 里调用一次 VisionUart_Init();
 *   3. 主循环里读 Vision_GetColor() / Vision_GetDigit()
 */
#ifndef BSP_VISION_UART_H_
#define BSP_VISION_UART_H_

#include <stdint.h>

/* 启动串口接收（在 main 里调一次） */
void VisionUart_Init(void);

/* 取最新颜色：0x01红 0x02黄 0x03绿 0x00灭 0xFF还没收到 */
uint8_t Vision_GetColor(void);

/* 取最新数字：1~9，0 表示没认出来 */
uint8_t Vision_GetDigit(void);

#endif /* BSP_VISION_UART_H_ */
