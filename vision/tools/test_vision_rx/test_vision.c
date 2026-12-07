/**
 * 视觉串口接收端自测（PC 上跑，不需要开发板）
 *
 * 目的：把固件里"收视觉数据"那段代码原封不动搬到电脑上，
 *       喂它相机真正会发出去的字节，确认它认得出来。
 *
 * 编译运行：sh run.sh
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "main.h"
#include "bsp_vision_uart.h"
#include "components_vision.h"

extern uint8_t *g_rx_buf;                 /* HAL 桩：字节该写到哪 */
extern UART_HandleTypeDef huart4;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);   /* 固件里的中断回调 */

static int pass = 0, fail = 0;

#define CHECK(cond, msg) do {                                        \
    if (cond) { printf("  [PASS] %s\n", msg); pass++; }              \
    else      { printf("  [FAIL] %s\n", msg); fail++; }              \
  } while (0)

/* ------------------------------------------------------------------ */
/* 组帧：按照相机那边 main.py 拼字节的方式，独立实现一遍 CRC8          */
/* 故意不和驱动共用代码，避免"自己验自己"                              */
/* ------------------------------------------------------------------ */
static uint8_t crc8(const uint8_t *buf, int n) {
  uint8_t c = 0x00;
  for (int i = 0; i < n; i++) {
    c ^= buf[i];
    for (int k = 0; k < 8; k++) {
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
    }
  }
  return c;
}

/* 把一帧塞进接收端：等效于串口线上真的来了这几个字节 */
static void feed_byte(uint8_t b) {
  *g_rx_buf = b;                          /* HAL 把收到的字节写进缓冲区 */
  HAL_UART_RxCpltCallback(&huart4);       /* 然后触发中断回调 */
}

/* 按 AA 55 LEN CMD DATA CRC8 组一帧并喂进去，顺带把字节打印出来 */
static void feed_frame(uint8_t cmd, uint8_t data) {
  uint8_t body[3] = { 1, cmd, data };
  uint8_t f[6] = { 0xAA, 0x55, 1, cmd, data, crc8(body, 3) };
  printf("    帧: %02X %02X %02X %02X %02X %02X\n",
         f[0], f[1], f[2], f[3], f[4], f[5]);
  for (int i = 0; i < 6; i++) feed_byte(f[i]);
}

/* 模拟固件主循环：每 10ms 调一次 Vision_Update（CFG_CTRL_HZ=100） */
static void pump(int times) {
  for (int i = 0; i < times; i++) { g_ms += 10; Vision_Update(); }
}

/* ================================================================== */
int main(void) {
  VisionUart_Init();   /* 驱动初始化（假 HAL 下就是清状态） */
  Vision_Init();       /* 防抖模块初始化 */

  /* ---------- 1. 相机发的四种颜色，固件认不认 ---------- */
  printf("\n===== 1. 四种颜色帧 =====\n");
  const uint8_t codes[4] = { 0x00, 0x01, 0x02, 0x03 };
  const char *names[4] = { "灭", "红", "绿", "黄" };

  for (int i = 0; i < 4; i++) {
    char msg[128];
    VisionUart_Init();
    feed_frame(0x22, codes[i]);
    snprintf(msg, sizeof msg, "颜色码 0x%02X(%s) 被正确解析", codes[i], names[i]);
    CHECK((int)(unsigned char)Vision_GetColor() == (int)codes[i], msg);
    CHECK(Vision_GetFrameCount() == 1, "  这帧计入了 frames");
  }

  /* ---------- 2. 连续三帧贴在一起（没有间隔） ---------- */
  printf("\n===== 2. 粘包：三帧背靠背 =====\n");
  VisionUart_Init();
  for (int i = 0; i < 3; i++) feed_frame(0x22, 0x02);
  CHECK(Vision_GetFrameCount() == 3, "三帧都被认出（帧数 = 3）");

  /* ---------- 3. 帧前面有垃圾字节 ---------- */
  printf("\n===== 3. 帧前有垃圾字节 =====\n");
  VisionUart_Init();
  feed_byte(0x00); feed_byte(0xAA); feed_byte(0x13);   /* 假装线路噪声 */
  feed_frame(0x22, 0x01);
  CHECK((int)(unsigned char)Vision_GetColor() == 1, "跳过垃圾后仍收到红");
  CHECK(Vision_GetFrameCount() == 1, "垃圾字节没有多算帧");

  /* ---------- 4. CRC 写错 ---------- */
  printf("\n===== 4. CRC 校验失败 =====\n");
  VisionUart_Init();
  feed_frame(0x22, 0x01);
  uint32_t n0 = Vision_GetFrameCount();
  feed_byte(0xAA); feed_byte(0x55); feed_byte(0x01);
  feed_byte(0x22); feed_byte(0x02); feed_byte(0x00);   /* 末字节故意错 */
  CHECK(Vision_GetFrameCount() == n0, "CRC 错的帧被丢弃");
  CHECK((int)(unsigned char)Vision_GetColor() == 1, "颜色没被错帧改写");

  /* ---------- 5. LEN 越界 ---------- */
  printf("\n===== 5. LEN 超过上限 =====\n");
  VisionUart_Init();
  feed_byte(0xAA); feed_byte(0x55); feed_byte(0x09);   /* 上限是 8 */
  feed_byte(0x22); feed_byte(0x01); feed_byte(0x00);
  feed_frame(0x22, 0x03);
  CHECK((int)(unsigned char)Vision_GetColor() == 3, "越界后能重新同步，收到黄");

  /* ---------- 6. 未知命令字 ---------- */
  printf("\n===== 6. 未知命令字 0x21 =====\n");
  VisionUart_Init();
  feed_frame(0x21, 0x01);
  printf("    frames = %u\n", (unsigned)Vision_GetFrameCount());
  CHECK(Vision_GetFrameCount() == 0, "未知 CMD 被静默丢弃（不计帧）");

  /* ---------- 7. 掉线判定 ---------- */
  printf("\n===== 7. 掉线判定 =====\n");
  VisionUart_Init();
  Vision_Init();
  feed_frame(0x22, 0x02);      /* 收到一帧绿 */
  pump(30);                    /* 300ms，颜色要稳 250ms 才认 */
  VisionState_t s = Vision_Get();
  CHECK(s.color == VISION_COLOR_GREEN, "持续 300ms 的绿 -> 认成绿");
  CHECK(s.alive == 1, "刚收到帧 -> alive = 1");

  pump(100);                   /* 再 1.0s 没有新帧 */
  s = Vision_Get();
  CHECK(s.alive == 1, "断 1.0s 仍在存活窗口内（阈值 1500ms）");

  pump(60);                    /* 累计 1.6s */
  s = Vision_Get();
  CHECK(s.alive == 0, "断 1.6s -> alive = 0");

  /* ---------- 8. 单帧误判防护 ---------- */
  printf("\n===== 8. 只闪一帧红 =====\n");
  VisionUart_Init();
  Vision_Init();
  feed_frame(0x22, 0x01);      /* 一帧红 */
  feed_frame(0x22, 0x00);      /* 立刻灭 */
  pump(40);
  s = Vision_Get();
  CHECK(s.color != VISION_COLOR_RED, "没有稳定 250ms 的红，不算红");

  /* ---------- 汇总 ---------- */
  printf("\n===== 结果：%d 通过 / %d 失败 =====\n\n", pass, fail);
  return fail ? 1 : 0;
}
