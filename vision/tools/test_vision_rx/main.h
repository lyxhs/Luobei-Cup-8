/**
 * 测试用的最小 main.h
 *
 * 固件里的 bsp_vision_uart.c 只用到下面这几样东西，把它们桩掉就能在 PC 上编译。
 * 注意：这里只是"长得像" STM32 的 HAL，不会真的操作任何硬件。
 */
#ifndef TEST_MAIN_H
#define TEST_MAIN_H

#include <stdint.h>

/* 假装有一个 UART 外设寄存器块，只为了能比较指针 */
typedef struct { uint32_t dummy; } UART_TypeDef;
#define UART4 ((UART_TypeDef *)0x40004C00u)

typedef struct { UART_TypeDef *Instance; } UART_HandleTypeDef;

typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;

#define UART4_IRQn 52

void HAL_NVIC_SetPriority(int irq, uint32_t preempt, uint32_t sub);
void HAL_NVIC_EnableIRQ(int irq);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p, uint16_t n);
uint32_t HAL_GetTick(void);

/* 测试脚本用它把"当前时间"往前推 */
extern uint32_t g_ms;

#endif /* TEST_MAIN_H */
