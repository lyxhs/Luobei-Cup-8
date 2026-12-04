/**
 * 视觉串口（USART2 / H4，PA2=TX、PA3=RX，115200 8N1）
 *
 * 接收用逐字节状态机：AA 55 LEN CMD DATA... CRC8
 * 收齐一帧后按 CMD 分发，结果存在全局变量里，主循环随时取。
 */
#include "bsp_vision_uart.h"

#include "main.h"

extern UART_HandleTypeDef huart2;

#define VIS_MAX_DATA   8U      /* 单帧 DATA 上限，超了当非法帧丢弃 */
#define VIS_CMD_LIGHT  0x22U   /* 红绿灯：1 字节 0无 1红 2绿 3黄 */
#define VIS_CMD_ROUTE  0x23U   /* 号码牌路线：1 字节 1~3 */

static uint8_t s_rx_byte;              /* 中断收到的单字节 */
static uint8_t s_state = 0;            /* 解析状态 */
static uint8_t s_len = 0;              /* 本帧 DATA 长度 */
static uint8_t s_cmd = 0;              /* 本帧命令字 */
static uint8_t s_idx = 0;              /* DATA 已收字节数 */
static uint8_t s_data[VIS_MAX_DATA];   /* DATA 缓冲 */

static volatile uint8_t  s_color = 0xFF;   /* 最新红绿灯 */
static volatile uint8_t  s_digit = 0;      /* 最新路线号 */
static volatile uint32_t s_frames = 0;     /* 累计有效帧数 */
static volatile uint32_t s_last_tick = 0;  /* 最近一帧时刻 */

/* CRC8 单字节推进（多项式 0x07） */
static uint8_t Vision_Crc8Byte(uint8_t c, uint8_t b) {
  c ^= b;
  for (uint8_t i = 0; i < 8u; i++) {
    c = (c & 0x80u) ? (uint8_t)((uint8_t)(c << 1) ^ 0x07u) : (uint8_t)(c << 1);
  }
  return c;
}

/* 对 LEN + CMD + DATA 算 CRC8，初值 0x00 */
static uint8_t Vision_Crc8(void) {
  uint8_t c = 0x00u;

  c = Vision_Crc8Byte(c, s_len);
  c = Vision_Crc8Byte(c, s_cmd);
  for (uint8_t k = 0; k < s_len; k++) {
    c = Vision_Crc8Byte(c, s_data[k]);
  }
  return c;
}

/* 一帧收齐且 CRC 正确后，按命令字存结果 */
static void Vision_Dispatch(void) {
  if (s_cmd == VIS_CMD_LIGHT && s_len >= 1u) {
    if (s_data[0] <= 3u) {
      s_color = s_data[0];
    }
  } else if (s_cmd == VIS_CMD_ROUTE && s_len >= 1u) {
    if (s_data[0] >= 1u && s_data[0] <= 9u) {
      s_digit = s_data[0];
    }
  } else {
    return;   /* 不认识的命令字，不计入帧数 */
  }

  if (s_frames < 0xFFFFFFFFu) {
    s_frames++;
  }
  s_last_tick = HAL_GetTick();
}

void VisionUart_Init(void) {
  s_state = 0;
  s_len = 0;
  s_cmd = 0;
  s_idx = 0;
  s_color = 0xFF;
  s_digit = 0;
  s_frames = 0;
  s_last_tick = 0;

  HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);
}

/* 串口收到 1 字节时由 HAL 调用 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART2) {
    const uint8_t b = s_rx_byte;

    switch (s_state) {
      case 0:                       /* 等帧头 1 */
        if (b == 0xAAu) {
          s_state = 1;
        }
        break;

      case 1:                       /* 等帧头 2 */
        s_state = (b == 0x55u) ? 2u : ((b == 0xAAu) ? 1u : 0u);
        break;

      case 2:                       /* LEN */
        if (b <= VIS_MAX_DATA) {
          s_len = b;
          s_state = 3;
        } else {
          s_state = 0;              /* 长度越界，重新同步 */
        }
        break;

      case 3:                       /* CMD */
        s_cmd = b;
        s_idx = 0;
        s_state = (s_len == 0u) ? 5u : 4u;
        break;

      case 4:                       /* DATA */
        s_data[s_idx++] = b;
        if (s_idx >= s_len) {
          s_state = 5;
        }
        break;

      default:                      /* CRC */
        if (b == Vision_Crc8()) {
          Vision_Dispatch();
        }
        s_state = 0;
        break;
    }

    HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);
  }
}

/* 溢出/噪声等错误会让 HAL 停掉接收，这里重新武装，避免静默断联 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART2) {
    s_state = 0;
    HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);
  }
}

uint8_t Vision_GetColor(void) {
  return s_color;
}

uint8_t Vision_GetDigit(void) {
  return s_digit;
}

uint32_t Vision_GetFrameCount(void) {
  return s_frames;
}

uint32_t Vision_GetFrameTick(void) {
  return s_last_tick;
}
