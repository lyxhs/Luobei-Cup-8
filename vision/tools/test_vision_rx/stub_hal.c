// HAL 桩：让固件以为自己在板子上跑。
// GetTick 返回能手动加的毫秒，Receive_IT 只记住"下次字节往哪写"，
// 中断回调由测试代码自己调。
#include "main.h"
#include <stddef.h>

uint8_t *g_rx_buf = NULL;   // 就是驱动里的 s_rx_byte
uint16_t g_rx_len = 0;
uint32_t g_ms = 0;

uint32_t HAL_GetTick(void) { return g_ms; }

void HAL_NVIC_SetPriority(int irq, uint32_t preempt, uint32_t sub) {
  (void)irq; (void)preempt; (void)sub;
}
void HAL_NVIC_EnableIRQ(int irq) { (void)irq; }

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p, uint16_t n) {
  (void)h;
  g_rx_buf = p;
  g_rx_len = n;
  return HAL_OK;
}

UART_TypeDef g_uart4_reg;
UART_TypeDef g_uart5_reg;

UART_HandleTypeDef huart4 = { &g_uart4_reg, { 115200u } };
UART_HandleTypeDef huart5 = { &g_uart5_reg, { 115200u } };

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h) { (void)h; return HAL_OK; }
