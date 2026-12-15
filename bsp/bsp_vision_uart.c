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
#define VIS_CMD_START  0x21U   /* 板子 -> 视觉：开始识别，1 字节 0x01 */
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
static volatile uint32_t s_bytes = 0;      /* 累计收到的原始字节数（诊断用） */
static volatile uint32_t s_crc_err = 0;    /* 累计 CRC 错帧数（诊断用） */
static volatile uint32_t s_last_tick = 0;  /* 最近一帧时刻 */
static volatile uint32_t s_irq_cnt = 0;    /* 进中断次数（诊断） */
static volatile uint32_t s_err_mask = 0;   /* PE/FE/NE/ORE 累计（诊断） */

static uint8_t  s_start_frame[6];          /* 发往视觉的 start 帧（CRC 在 Init 里算） */
static uint32_t s_start_cnt = 0;           /* 已发出 start 帧数 */
static uint32_t s_start_next = 0;          /* 下一帧 start 的时刻（HAL_GetTick） */

/* 运行时 start 发送开关：1 = 正常发，0 = 停发。
 * 调试用：ST-Link/GDB 直接写这个变量就能停/恢复，不用重编译。
 * 例：set var Vis_Start_En_Val = 0 */
volatile uint8_t Vis_Start_En_Val = 1U;

#if CFG_VISION_RAW_DEBUG
/* 诊断：最近 64 个收到的原始字节，按时间顺序（旧的在前、新的在后）。
 * 数据速率只有几十 B/s，逐字节左移一次的开销可以忽略。
 * ST-Link 直接读 Vis_Raw_Buf / Vis_Raw_Count 就能看到线上到底是什么。 */
#define VIS_RAW_N 64U
volatile uint8_t  Vis_Raw_Buf[VIS_RAW_N];
volatile uint32_t Vis_Raw_Count = 0;
#endif

/* CRC8 单字节推进（多项式 0x07） */
static uint8_t Vision_Crc8Byte(uint8_t c, uint8_t b) {
  c ^= b;
  for (uint8_t i = 0; i < 8u; i++) {
    c = (c & 0x80u) ? (uint8_t)((uint8_t)(c << 1) ^ 0x07u) : (uint8_t)(c << 1);
  }
  return c;
}

/* 对一段字节算 CRC8，初值 0x00 */
static uint8_t Vision_Crc8Buf(const uint8_t *buf, uint8_t n) {
  uint8_t c = 0x00u;

  while (n--) {
    c = Vision_Crc8Byte(c, *buf++);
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
  s_bytes = 0;
  s_crc_err = 0;
  s_last_tick = 0;
  s_irq_cnt = 0;
  s_err_mask = 0;

#if CFG_VISION_RAW_DEBUG
  for (uint8_t i = 0U; i < VIS_RAW_N; i++) {
    Vis_Raw_Buf[i] = 0U;
  }
  Vis_Raw_Count = 0;
#endif

  /* start 帧：AA 55 01 21 01 D7。
   * CRC 用同一份 Vision_Crc8Byte 现算，避免手抄常量抄错（应为 0xD7）。 */
  s_start_frame[0] = 0xAAu;
  s_start_frame[1] = 0x55u;
  s_start_frame[2] = 0x01u;            /* LEN：1 字节 DATA */
  s_start_frame[3] = VIS_CMD_START;
  s_start_frame[4] = 0x01u;            /* 0x01 = 开始识别 */
  s_start_frame[5] = Vision_Crc8Buf(&s_start_frame[2], 3u);
  s_start_cnt = 0;
  s_start_next = HAL_GetTick();        /* 第一次 Vision_Task 立刻发 */

  /* CubeMX 里两路波特率可能不一致，这里统一按相机设置 */
  VIS_HANDLE.Init.BaudRate = 115200;
  (void)HAL_UART_Init(&VIS_HANDLE);

  HAL_NVIC_SetPriority(VIS_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(VIS_IRQn);
  HAL_UART_Receive_IT(&VIS_HANDLE, &s_rx_byte, 1);
}

/* 直接写 DR 发一串字节（不碰 HAL 的 gState / Lock，见头文件说明）。
 * 6 字节 @115200 约 0.52ms，按 200ms 周期发，占用可以忽略。
 * guard 是防呆：TX 时钟/引脚没起来时 TXE 永远不置位，不能让主循环卡死。 */
static void Vision_WriteRaw(const uint8_t *buf, uint8_t n) {
  for (uint8_t i = 0; i < n; i++) {
    uint32_t guard = 0u;
    while (__HAL_UART_GET_FLAG(&VIS_HANDLE, UART_FLAG_TXE) == RESET) {
      if (++guard >= 50000u) {
        return;
      }
    }
    VIS_HANDLE.Instance->DR = (uint16_t)buf[i];
  }
}

void Vision_Task(void) {
#if (CFG_VISION_START_ENABLE != 0) && (CFG_VISION_START_PERIOD_MS > 0)
  if (Vis_Start_En_Val == 0U) {
    return;                 /* 运行时被关掉：停发 start，但接收/计数照常 */
  }
  uint32_t now = HAL_GetTick();

  if ((int32_t)(now - s_start_next) >= 0) {
    s_start_next = now + (uint32_t)CFG_VISION_START_PERIOD_MS;
    Vision_WriteRaw(s_start_frame, (uint8_t)sizeof(s_start_frame));
    if (s_start_cnt < 0xFFFFFFFFu) {
      s_start_cnt++;
    }
  }
#endif
}

uint32_t Vision_GetStartCount(void) {
  return s_start_cnt;
}

/* 串口收到 1 字节时由 HAL 调用 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == VIS_INSTANCE) {
    const uint8_t b = s_rx_byte;

    if (s_bytes < 0xFFFFFFFFu) {
      s_bytes++;          /* 只要进中断就计数，用于区分"没收到"和"收到但 CRC 错" */
    }

#if CFG_VISION_RAW_DEBUG
    /* 保留最近 64 字节（时间顺序） */
    for (uint8_t i = 1U; i < VIS_RAW_N; i++) {
      Vis_Raw_Buf[i - 1U] = Vis_Raw_Buf[i];
    }
    Vis_Raw_Buf[VIS_RAW_N - 1U] = b;
    if (Vis_Raw_Count < 0xFFFFFFFFu) {
      Vis_Raw_Count++;
    }
#endif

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
