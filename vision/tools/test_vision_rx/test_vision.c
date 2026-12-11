// 视觉串口接收端自测，在 PC 上跑，不用开发板。
// 把固件里收视觉数据那段原样搬过来，喂它相机真正会发的字节，
// 看它认不认。编译运行：sh run.sh
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "main.h"
#include "bsp_vision_uart.h"
#include "components_vision.h"

extern uint8_t *g_rx_buf;
extern UART_HandleTypeDef huart4;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);

static int pass = 0, fail = 0;

#define CHECK(cond, msg) do {                                        \
    if (cond) { printf("  [PASS] %s\n", msg); pass++; }              \
    else      { printf("  [FAIL] %s\n", msg); fail++; }              \
  } while (0)

// 驱动里 VIS_INSTANCE 由 app_config.h 的 CFG_VISION_ON_UART5 决定，
// 现在板子上视觉接 U10（UART5），所以喂给 huart5。
#define VIS_TEST_UART huart5

// 等效于串口线上真来了一个字节
static void feed_byte(uint8_t b) {
  *g_rx_buf = b;
  HAL_UART_RxCpltCallback(&VIS_TEST_UART);
}

// CRC8：多项式 0x07、初值 0x00，覆盖 LEN + CMD + DATA
static uint8_t crc8(const uint8_t *p, int n) {
  uint8_t c = 0;
  for (int i = 0; i < n; i++) {
    c ^= p[i];
    for (int b = 0; b < 8; b++) {
      c = (c & 0x80u) ? (uint8_t)((c << 1) ^ 0x07u) : (uint8_t)(c << 1);
    }
  }
  return c;
}

// AA 55 LEN CMD DATA CRC8，LEN 固定 1，所以整帧 6 字节
static void feed_frame(uint8_t cmd, uint8_t data) {
  uint8_t body[3] = { 0x01, cmd, data };
  uint8_t f[6] = { 0xAA, 0x55, body[0], body[1], body[2], crc8(body, 3) };
  printf("    帧: %02X %02X %02X %02X %02X %02X\n", f[0], f[1], f[2], f[3], f[4], f[5]);
  for (int i = 0; i < 6; i++) feed_byte(f[i]);
}

// 每 10ms 调一次 Vision_Update，跟固件主循环一样
static void pump(int times) {
  for (int i = 0; i < times; i++) { g_ms += 10; Vision_Update(); }
}

int main(void) {
  VisionUart_Init();
  Vision_Init();

  printf("\n1) 四种颜色\n");
  const uint8_t codes[4] = { 0x00, 0x01, 0x02, 0x03 };
  const char *names[4] = { "灭", "红", "绿", "黄" };
  for (int i = 0; i < 4; i++) {
    char msg[128];
    VisionUart_Init();
    feed_frame(0x22, codes[i]);
    snprintf(msg, sizeof msg, "颜色码 0x%02X(%s) 被正确解析", codes[i], names[i]);
    CHECK((int)(unsigned char)Vision_GetColor() == (int)codes[i], msg);
    CHECK(Vision_GetFrameCount() == 1, "  这帧计入 frames");
  }

  printf("\n2) 三帧背靠背（粘包）\n");
  VisionUart_Init();
  for (int i = 0; i < 3; i++) feed_frame(0x22, 0x02);
  CHECK(Vision_GetFrameCount() == 3, "三帧都认出来了");

  printf("\n3) 帧前面有垃圾字节\n");
  VisionUart_Init();
  feed_byte(0x00); feed_byte(0xAA); feed_byte(0x13);
  feed_frame(0x22, 0x01);
  CHECK((int)(unsigned char)Vision_GetColor() == 1, "跳过垃圾仍收到红");
  CHECK(Vision_GetFrameCount() == 1, "垃圾不多算帧");

  printf("\n4) 半帧断掉后能恢复\n");
  VisionUart_Init();
  feed_byte(0xAA); feed_byte(0x55); feed_byte(0x01); feed_byte(0x22);   // 少了 DATA 和 CRC
  feed_frame(0x22, 0x03);
  feed_frame(0x22, 0x03);
  CHECK((int)(unsigned char)Vision_GetColor() == 3, "重新同步后收到黄");

  printf("\n5) 灯色越界（0x22 07）\n");
  VisionUart_Init();
  feed_frame(0x22, 0x07);
  /* 固件的语义：越界值不采信（颜色不动，仍是初值 0xFF），
     但帧本身是完整收到且 CRC 正确的，所以照样计入帧数——它证明链路活着。 */
  CHECK(Vision_GetFrameCount() == 1, "越界值不采信，但帧照算");
  CHECK((int)(unsigned char)Vision_GetColor() == 0xFF, "颜色保持初值，没被 0x07 污染");
  feed_frame(0x22, 0x02);
  CHECK((int)(unsigned char)Vision_GetColor() == 2, "随后正常帧照收");

  printf("\n6) 未知命令字 0x30\n");
  VisionUart_Init();
  feed_frame(0x30, 0x01);
  printf("    frames = %u\n", (unsigned)Vision_GetFrameCount());
  CHECK(Vision_GetFrameCount() == 0, "未知 CMD 静默丢掉，不计帧");

  printf("\n7) 路线号 0x23\n");
  VisionUart_Init();
  feed_frame(0x23, 0x02);
  CHECK((int)(unsigned char)Vision_GetDigit() == 2, "路线号 2 解析正确");
  CHECK(Vision_GetFrameCount() == 1, "路线帧也计入 frames");

  printf("\n8) 心跳帧 0x21\n");
  VisionUart_Init();
  Vision_Init();
  feed_frame(0x21, 0x11);
  CHECK(Vision_GetFrameCount() == 1, "心跳计入 frames");
  CHECK(Vision_GetHeartbeat() == 0x11, "心跳序号被记住");
  CHECK((int)(unsigned char)Vision_GetColor() == 0xFF, "心跳不动灯色");
  CHECK((int)(unsigned char)Vision_GetDigit() == 0, "心跳不动路线");

  // 只发心跳、一帧灯色都不发，主控也必须认为视觉活着
  VisionUart_Init();
  Vision_Init();
  for (int i = 0; i < 4; i++) {
    feed_frame(0x21, (uint8_t)i);
    pump(20);                     // 每 200ms 一跳
  }
  {
    VisionState_t hb = Vision_Get();
    CHECK(hb.alive == 1, "只发心跳也让 alive = 1");
  }

  printf("\n9) 掉线判定\n");
  VisionUart_Init();
  Vision_Init();
  feed_frame(0x22, 0x02);
  pump(30);                    // 300ms，颜色要稳 250ms 才认
  VisionState_t s = Vision_Get();
  CHECK(s.color == VISION_COLOR_GREEN, "稳住 300ms 的绿 -> 认绿");
  CHECK(s.alive == 1, "刚收到帧，alive = 1");

  pump(100);                   // 再 1.0s 没新帧
  s = Vision_Get();
  CHECK(s.alive == 1, "断 1.0s 还在存活窗口（阈值 1500ms）");

  pump(60);                    // 累计 1.6s
  s = Vision_Get();
  CHECK(s.alive == 0, "断 1.6s -> alive = 0");

  printf("\n10) 只闪一帧红\n");
  VisionUart_Init();
  Vision_Init();
  feed_frame(0x22, 0x01);
  feed_frame(0x22, 0x00);      // 马上又灭
  pump(40);
  s = Vision_Get();
  CHECK(s.color != VISION_COLOR_RED, "没稳住 250ms 的红不算红");

  printf("\n结果：%d 通过 / %d 失败\n\n", pass, fail);
  return fail ? 1 : 0;
}
