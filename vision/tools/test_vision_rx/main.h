// 测试用的最小 main.h：bsp_vision_uart.c 只用到下面这些东西，
// 桩掉就能在 PC 上编译，不会碰任何硬件。
#ifndef TEST_MAIN_H
#define TEST_MAIN_H

#include <stdint.h>

/* 真实寄存器用内存变量代替：SR 初值 0x80 = TXE 常置位，
 * 这样 Vision_Task() 里的发送等待不会卡死。 */
typedef struct {
  volatile uint32_t SR;
  volatile uint32_t DR;
} UART_TypeDef;

extern UART_TypeDef s_uart4_regs;
extern UART_TypeDef s_uart5_regs;

#define UART4 (&s_uart4_regs)
#define UART5 (&s_uart5_regs)

typedef struct { uint32_t BaudRate; } UART_InitTypeDef;
typedef struct {
  UART_TypeDef *Instance;
  UART_InitTypeDef Init;
} UART_HandleTypeDef;

typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;

#define UART4_IRQn 52
#define UART5_IRQn 53

/* 固件发 start 帧时用到的 HAL 宏 */
#define UART_FLAG_TXE 0x00000080u
#define RESET         0u
#define __HAL_UART_GET_FLAG(h, f) ((((h)->Instance->SR) & (f)) != 0u)

void HAL_NVIC_SetPriority(int irq, uint32_t preempt, uint32_t sub);
void HAL_NVIC_EnableIRQ(int irq);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p, uint16_t n);
uint32_t HAL_GetTick(void);

extern uint32_t g_ms;   // 测试里手动往前推

#endif