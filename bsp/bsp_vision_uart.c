/**
 * 视觉串口（串口号见 app_config.h 的 CFG_VISION_ON_UART5）
 *   串口 1 = U10：UART5，PC12=TX、PD2=RX
 *   串口 2 = H3 ：UART4，PC10=TX、PC11=RX
 *
 * 接收用逐字节状态机：AA 55 LEN CMD DATA... CRC8
 * 收齐一帧后按 CMD 分发，结果存在全局变量里，主循环随时取。
 */
#include "bsp_vision_uart.h"

#include "main.h"
#include "app_config.h"

#if CFG_VISION_ON_UART5
  #define VIS_HANDLE    huart5
  #define VIS_INSTANCE  UART5
  #define VIS_IRQn      UART5_IRQn
#else
  #define VIS_HANDLE    huart4
  #define VIS_INSTANCE  UART4
  #define VIS_IRQn      UART4_IRQn
#endif

extern UART_HandleTypeDef VIS_HANDLE;

#define VIS_MAX_DATA   8U      /* 单帧 DATA 上限，超了当非法帧丢弃 */
#define VIS_CMD_HEARTBEAT 0x21U  /* 心跳：1 字节递增序号，只用来判视觉是否存活 */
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
static volatile uint8_t  s_hb_seq = 0;     /* 最新心跳序号（视觉每 200ms 加 1） */
static volatile uint32_t s_frames = 0;     /* 累计有效帧数 */
static volatile uint32_t s_bytes = 0;      /* 累计收到的原始字节数（诊断用） */
static volatile uint32_t s_crc_err = 0;    /* 累计 CRC 错帧数（诊断用） */
static volatile uint32_t s_last_tick = 0;  /* 最近一帧时刻 */
static volatile uint32_t s_irq_cnt = 0;    /* 进中断次数（诊断） */
static volatile uint32_t s_err_mask = 0;   /* PE/FE/NE/ORE 累计（诊断） */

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
  } else if (s_cmd == VIS_CMD_HEARTBEAT && s_len >= 1u) {
    s_hb_seq = s_data[0];   /* 只记序号，不动颜色和路线 */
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
  s_hb_seq = 0;
  s_frames = 0;
  s_bytes = 0;
  s_crc_err = 0;
  s_last_tick = 0;
  s_irq_cnt = 0;
  s_err_mask = 0;

  /* CubeMX 里两路波特率可能不一致，这里统一按相机设置 */
  VIS_HANDLE.Init.BaudRate = 115200;
  (void)HAL_UART_Init(&VIS_HANDLE);

  HAL_NVIC_SetPriority(VIS_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(VIS_IRQn);
  HAL_UART_Receive_IT(&VIS_HANDLE, &s_rx_byte, 1);
}

/* 串口收到 1 字节时由 HAL 调用 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == VIS_INSTANCE) {
    const uint8_t b = s_rx_byte;

    if (s_bytes < 0xFFFFFFFFu) {
      s_bytes++;          /* 只要进中断就计数，用于区分"没收到"和"收到但 CRC 错" */
    }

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
        } else if (s_crc_err < 0xFFFFFFFFu) {
          s_crc_err++;              /* 帧头对上了但校验不过：波特率偏或线受干扰 */
        }
        s_state = 0;
        break;
    }

    HAL_UART_Receive_IT(&VIS_HANDLE, &s_rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == VIS_INSTANCE) {
    s_state = 0;
    HAL_UART_Receive_IT(&VIS_HANDLE, &s_rx_byte, 1);
  }
}

int Vision_GetColor(void) {
  return s_color;
}

int Vision_GetDigit(void) {
  return s_digit;
}

uint32_t Vision_GetFrameCount(void) {
  return s_frames;
}

/* 最新心跳序号：台架上看着它每 200ms 涨一次，就说明视觉那条链是活的 */
uint8_t Vision_GetHeartbeat(void) {
  return s_hb_seq;
}

/* 原始字节数：不涨就说明线上一个字节都没有（线/口/相机没发） */
uint32_t Vision_GetByteCount(void) {
  return s_bytes;
}

/* CRC 错帧数：字节涨、这里也涨，说明收到东西但没解析对 */
uint32_t Vision_GetCrcErrCount(void) {
  return s_crc_err;
}

uint32_t Vision_GetFrameTick(void) {
  return s_last_tick;
}

/* 由串口中断入口调用（在 HAL_UART_IRQHandler 之前），只统计不改寄存器。
 * 用来区分"线上没有电平跳变"和"有跳变但每帧都解析失败"。 */
void Vision_IrqMark(void) {
  if (s_irq_cnt < 0xFFFFFFFFu) {
    s_irq_cnt++;
  }
  s_err_mask |= (uint32_t)(VIS_INSTANCE->SR & 0x0Fu);   /* PE/FE/NE/ORE */
}

uint32_t Vision_GetIrqCount(void) {
  return s_irq_cnt;
}

uint32_t Vision_GetErrMask(void) {
  return s_err_mask;
}
