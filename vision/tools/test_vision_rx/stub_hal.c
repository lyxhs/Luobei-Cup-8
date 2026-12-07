/**
 * HAL 桩函数
 *
 * 作用：让固件代码以为自己在一个真板子上跑。
 *  - HAL_GetTick() 返回一个我们可以手动推进的毫秒计数
 *  - HAL_UART_Receive_IT() 只记下"下一次收到字节往哪儿写"
 *  - 中断回调不靠真中断，由测试代码直接调用
 */
#include "main.h"
#include <stddef.h>

uint8_t *g_rx_buf = NULL;   /* HAL 收到字节要写的位置（就是驱动里的 s_rx_byte） */
uint16_t g_rx_len = 0;
uint32_t g_ms = 0;          /* 假的系统毫秒数，测试里手动 += 10 */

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

/* 驱动里 extern 的就是这个 */
UART_HandleTypeDef huart4 = { (UART_TypeDef *)0x40004C00u };
