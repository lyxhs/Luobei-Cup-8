/**
 *
 *  Created by KoiAppler on 2026/11/20.
 *
 * 原理：
 *   视觉一次发 3个字节，用状态机按顺序收：
 *   状态0 ：等帧头 0xAA
 *   状态1 ：收数据字节
 *   状态2 ：等帧尾 0x55
 *   收齐一帧就解析，存进全局变量，主循环随时可以取。
 *
 */
#include "bsp_vision_uart.h"

#include "main.h"

extern UART_HandleTypeDef huart1;

static uint8_t s_rx_byte;                /* 每收到的一个字节 */
static uint8_t s_state = 0;              /* 状态机的状态 */
static uint8_t s_data = 0;               /* 暂存数据字节 */
static volatile uint8_t s_color = 0xFF;  /* 最新颜色 */
static volatile uint8_t s_digit = 0;     /* 最新数字 */

void VisionUart_Init(void) {
  s_state = 0;
  s_color = 0xFF;
  s_digit = 0;
  HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* 开启「收 1 字节」中断，收满一个就进 HAL_UART_RxCpltCallback */
  HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1);
}

/* 串口收到 1 字节时，HAL 库会自动调这个函数 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    const uint8_t b = s_rx_byte;

    if (s_state == 0) {
      if (b == 0xAA) {
        s_state = 1;   /* 收到帧头，进入下一状态 */
      }
    } else if (s_state == 1) {
      s_data = b;      /* 收数据 */
      s_state = 2;
    } else {
      if (b == 0x55) { /* 收到帧尾，一帧完整 */
        if (s_data <= 0x03) {
          s_color = s_data;        /* 0x00~0x03 = 颜色 */
        } else if (s_data >= 0x20 && s_data <= 0x29) {
          s_digit = s_data - 0x20; /* 0x20+数字 = 数字 */
        }
      }
      s_state = 0;     /* 不管成功失败，都重置状态 */
    }

    HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1);
  }
}

/**
 * @brief 串口错误恢复（示例版没有这个函数，是本次集成补的关键拼图）
 * 溢出/噪声等硬件错误会让 HAL 停掉整个接收流程且不再触发
 * RxCpltCallback——不在这里重新开接收，视觉数据就会"悄无声息断联"，
 * 而且车看起来一切正常，极难排查。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    /* 错误标志 HAL 已在 Abort 流程里处理，直接重开接收 */
    HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1);
  }
}

uint8_t Vision_GetColor(void) {
  return s_color;
}

uint8_t Vision_GetDigit(void) {
  return s_digit;
}
