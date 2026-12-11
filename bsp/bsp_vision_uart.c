/**
 * 视觉串口（UART4 / H3，PC10=TX、PC11=RX，115200 8N1）
 *
 * 接收用逐字节状态机：AA 55 CMD DATA，固定 4 字节
 * 收齐一帧后按 CMD 分发，结果存在全局变量里，主循环随时取。
 */
#include "bsp_vision_uart.h"

#include "main.h"

extern UART_HandleTypeDef huart4;

#define VIS_CMD_HEARTBEAT 0x21U /* 心跳：1 字节序号，只为证明视觉程序还活着 */
#define VIS_CMD_LIGHT  0x22U   /* 红绿灯：1 字节 0无 1红 2绿 3黄 */
#define VIS_CMD_ROUTE  0x23U   /* 号码牌路线：1 字节 1~9 */

static uint8_t s_rx_byte;              /* 中断收到的单字节 */
static uint8_t s_state = 0;            /* 解析状态 */
static uint8_t s_cmd = 0;              /* 本帧命令字 */

static volatile uint8_t  s_color = 0xFF;   /* 最新红绿灯 */
static volatile uint8_t  s_digit = 0;      /* 最新路线号 */
static volatile uint8_t  s_hb_seq = 0;     /* 最近一次心跳序号（只做观测） */
static volatile uint32_t s_frames = 0;     /* 累计有效帧数 */
static volatile uint32_t s_last_tick = 0;  /* 最近一帧时刻 */

/* 一帧收齐后按命令字存结果，不合法的数据直接丢、也不计帧 */
static void Vision_Dispatch(uint8_t cmd, uint8_t data) {
  if (cmd == VIS_CMD_LIGHT) {
    if (data > 3u) {
      return;
    }
    s_color = data;
  } else if (cmd == VIS_CMD_ROUTE) {
    if (data < 1u || data > 9u) {
      return;
    }
    s_digit = data;
  } else if (cmd == VIS_CMD_HEARTBEAT) {
    /* 心跳只证明"视觉还在跑"，不动颜色和路线。
       收到它也算一帧，Vision_GetFrameCount 才涨，Vision_Get().alive 才为 1 */
    s_hb_seq = data;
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
  s_cmd = 0;
  s_color = 0xFF;
  s_digit = 0;
  s_hb_seq = 0;
  s_frames = 0;
  s_last_tick = 0;

  HAL_NVIC_SetPriority(UART4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(UART4_IRQn);
  HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1);
}

/* 串口收到 1 字节时由 HAL 调用 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == UART4) {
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

      case 2:                       /* CMD */
        s_cmd = b;
        s_state = 3;
        break;

      default:                      /* DATA */
        s_state = 0;
        Vision_Dispatch(s_cmd, b);
        break;
    }

    HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == UART4) {
    s_state = 0;
    HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1);
  }
}

int Vision_GetColor(void) {
  return s_color;
}

int Vision_GetDigit(void) {
  return s_digit;
}

uint8_t Vision_GetHeartbeat(void) {
  return s_hb_seq;
}

uint32_t Vision_GetFrameCount(void) {
  return s_frames;
}

uint32_t Vision_GetFrameTick(void) {
  return s_last_tick;
}
