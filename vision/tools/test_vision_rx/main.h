// 测试用的最小 main.h：bsp_vision_uart.c 只用到下面这些东西，
// 桩掉就能在 PC 上编译，不会碰任何硬件。
#ifndef TEST_MAIN_H
#define TEST_MAIN_H

#include <stdint.h>

typedef struct { volatile uint32_t SR; } UART_TypeDef;
extern UART_TypeDef g_uart4_reg, g_uart5_reg;
#define UART4 (&g_uart4_reg)
#define UART5 (&g_uart5_reg)

typedef struct { uint32_t BaudRate; } UART_InitTypeDef;
typedef struct { UART_TypeDef *Instance; UART_InitTypeDef Init; } UART_HandleTypeDef;

typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;

#define UART4_IRQn 52
#define UART5_IRQn 53

extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef huart5;

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h);

void HAL_NVIC_SetPriority(int irq, uint32_t preempt, uint32_t sub);
void HAL_NVIC_EnableIRQ(int irq);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p, uint16_t n);
uint32_t HAL_GetTick(void);

extern uint32_t g_ms;   // 测试里手动往前推

#endif
