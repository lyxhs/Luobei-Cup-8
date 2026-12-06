//
// Created by KoiAppler on 2026/12/6.
//
// 总线舵机驱动（车端）实现，接口与协议见 bsp_servo.h
//

#include "bsp_servo.h"
#include "main.h"

#include <string.h>

extern UART_HandleTypeDef huart1;   /* CubeMX 生成，PB6 = USART1_TX */

#define SERVO_GPIO_PORT     GPIOB
#define SERVO_GPIO_PIN      GPIO_PIN_6

#define SERVO_ST_IDLE       0u      /* 空闲 */
#define SERVO_ST_RX         1u      /* 回收复窗口 */
#define SERVO_ST_SETTLE     2u      /* 等 PMOD 生效 */

typedef struct {
    char    cmd[20];
    uint8_t expect;                 /* 1 = 读类，要等回复 */
    uint8_t is_pmod;                /* 1 = 模式切换 */
} ServoJob_t;

ServoState_t Servo_State;           /* 观测口，SWD 展开看 */

static ServoJob_t s_q[SERVO_QUEUE_LEN];
static uint8_t s_qh;
static uint8_t s_qt;
static uint8_t s_qn;

static uint8_t  s_state = SERVO_ST_IDLE;
static uint8_t  s_expect;
static uint8_t  s_is_pmod;
static uint32_t s_deadline;
static uint32_t s_hold_until;

static char    s_sent[20];          /* 上一条发出的指令，用来丢回显 */
static uint8_t s_sent_len;
static char    s_rx[40];
static uint8_t s_rx_len;

/* ---------------- 单线电平 ---------------- */
static void line_cfg(uint32_t mode, uint32_t pull)
{
    GPIO_InitTypeDef g = {0};
    g.Pin   = SERVO_GPIO_PIN;
    g.Mode  = mode;
    g.Pull  = pull;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SERVO_GPIO_PORT, &g);
}

static void line_tx(void)
{
#if SERVO_LINE_HAS_PULLUP
    line_cfg(GPIO_MODE_AF_OD, GPIO_NOPULL);
#else
    line_cfg(GPIO_MODE_AF_PP, GPIO_NOPULL);
#endif
}

/* 空闲必须是高电平 */
static void line_idle(void)
{
#if SERVO_LINE_HAS_PULLUP
    line_cfg(GPIO_MODE_AF_OD, GPIO_NOPULL);
#else
    line_cfg(GPIO_MODE_INPUT, GPIO_PULLUP);
#endif
}

/* 清 RX 残留（读 DR 同时清 RXNE / ORE） */
static void rx_flush(void)
{
    USART_TypeDef *U = huart1.Instance;
    uint32_t sr;
    while (((sr = U->SR) & (USART_SR_RXNE | USART_SR_ORE)) != 0u) {
        (void)U->DR;
    }
}

static void rx_drain(void)
{
    USART_TypeDef *U = huart1.Instance;
    uint32_t sr;
    while (((sr = U->SR) & (USART_SR_RXNE | USART_SR_ORE)) != 0u) {
        uint8_t b = (uint8_t)(U->DR & 0xFFu);
        if ((sr & USART_SR_RXNE) == 0u) {
            continue;               /* 只有溢出，没有新字节 */
        }
        if (s_rx_len < (uint8_t)(sizeof(s_rx) - 1u)) {
            s_rx[s_rx_len++] = (char)b;
        }
    }
}

/* ---------------- 指令拼装 ---------------- */
static void put_u3(char *p, uint16_t v)
{
    if (v > 999u) v = 999u;
    p[0] = (char)('0' + v / 100u);
    p[1] = (char)('0' + (v / 10u) % 10u);
    p[2] = (char)('0' + v % 10u);
}

static void put_u4(char *p, uint16_t v)
{
    if (v > 9999u) v = 9999u;
    p[0] = (char)('0' + v / 1000u);
    p[1] = (char)('0' + (v / 100u) % 10u);
    p[2] = (char)('0' + (v / 10u) % 10u);
    p[3] = (char)('0' + v % 10u);
}

/* #001P1500T0100! */
static void build_move(char *c, uint8_t id, uint16_t pos, uint16_t time_ms)
{
    c[0] = '#';
    put_u3(c + 1, id);
    c[4] = 'P';
    put_u4(c + 5, pos);
    c[9] = 'T';
    put_u4(c + 10, time_ms);
    c[14] = '!';
    c[15] = '\0';
}

/* #001PMOD5! */
static void build_mode(char *c, uint8_t id, uint8_t mode)
{
    c[0] = '#';
    put_u3(c + 1, id);
    c[4] = 'P';
    c[5] = 'M';
    c[6] = 'O';
    c[7] = 'D';
    c[8] = (char)('0' + (mode % 10u));
    c[9] = '!';
    c[10] = '\0';
}

/* #001PRAD! 等 */
static void build_read(char *c, uint8_t id, const char *what)
{
    c[0] = '#';
    put_u3(c + 1, id);
    c[4] = 'P';
    c[5] = what[0];
    c[6] = what[1];
    c[7] = what[2];
    c[8] = '!';
    c[9] = '\0';
}

/* ---------------- 回复解析 ---------------- */
/* 取 buf[skip..n) 里第一条 "#...!" */
static uint8_t extract_frame(const char *buf, uint8_t n, uint8_t skip,
                             char *out, uint8_t cap)
{
    uint8_t i = skip;

    while (i < n && buf[i] != '#') i++;
    if (i >= n) return 0u;

    uint8_t start = i;
    while (i < n && buf[i] != '!') i++;
    if (i >= n) return 0u;

    uint8_t len = (uint8_t)(i - start + 1u);
    if (len < 6u || len > (uint8_t)(cap - 1u)) return 0u;

    memcpy(out, buf + start, len);
    out[len] = '\0';
    return 1u;
}

static void parse_frame(const char *fr)
{
    if (fr[1] < '0' || fr[1] > '9' || fr[2] < '0' || fr[2] > '9'
        || fr[3] < '0' || fr[3] > '9') {
        return;
    }
    uint8_t id = (uint8_t)((fr[1] - '0') * 100 + (fr[2] - '0') * 10 + (fr[3] - '0'));
    if (id < 1u || id > SERVO_ID_MAX) return;

    uint8_t k = (uint8_t)(id - 1u);
    uint8_t mask = (uint8_t)(1u << k);
    const char *b = fr + 4;

    Servo_State.online_mask |= mask;

    if (strncmp(b, "MOD", 3) == 0) {             /* #001MOD5! */
        Servo_State.mode[k] = (uint8_t)(b[3] - '0');
        Servo_State.mode_valid |= mask;
    } else if (b[0] == 'P') {                    /* #001P1500! */
        uint16_t v = 0;
        const char *s = b + 1;
        while (*s >= '0' && *s <= '9') {
            v = (uint16_t)(v * 10u + (uint16_t)(*s - '0'));
            s++;
        }
        Servo_State.pos[k] = v;
        Servo_State.pos_valid |= mask;
    } else if (b[0] == 'T') {                    /* #001T35V79! */
        uint16_t t = 0;
        const char *s = b + 1;
        while (*s >= '0' && *s <= '9') {
            t = (uint16_t)(t * 10u + (uint16_t)(*s - '0'));
            s++;
        }
        if (*s == 'V') {
            uint16_t v = 0;
            s++;
            while (*s >= '0' && *s <= '9') {
                v = (uint16_t)(v * 10u + (uint16_t)(*s - '0'));
                s++;
            }
            Servo_State.volt_x10[k] = v;
        }
    }
    Servo_State.frames++;                        /* VERSION 回复不解析，收到即在线 */
}

/* ---------------- 队列 ---------------- */
static int enqueue(const char *cmd, uint8_t expect, uint8_t is_pmod)
{
    if (s_qn >= SERVO_QUEUE_LEN) {
        Servo_State.last_err = 2u;
        return -1;
    }
    ServoJob_t *j = &s_q[s_qt];
    strncpy(j->cmd, cmd, sizeof(j->cmd) - 1u);
    j->cmd[sizeof(j->cmd) - 1u] = '\0';
    j->expect  = expect;
    j->is_pmod = is_pmod;
    s_qt = (uint8_t)((s_qt + 1u) % SERVO_QUEUE_LEN);
    s_qn++;
    Servo_State.queue_len = s_qn;
    return 0;
}

static int send_now(const ServoJob_t *j)
{
    uint8_t n = (uint8_t)strlen(j->cmd);
    if (n == 0u || n >= (uint8_t)sizeof(s_sent)) return -1;

    memcpy(s_sent, j->cmd, n);
    s_sent[n] = '\0';
    s_sent_len = n;

    rx_flush();
    line_tx();
    HAL_StatusTypeDef st = HAL_UART_Transmit(&huart1, (uint8_t *)j->cmd, n, 20u);
    line_idle();

    if (st != HAL_OK) {
        Servo_State.last_err = 3u;
        return -1;
    }

    s_rx_len  = 0;
    s_expect  = j->expect;
    s_is_pmod = j->is_pmod;
    s_deadline = HAL_GetTick() + (j->expect ? SERVO_RX_TIMEOUT_MS : SERVO_TX_ECHO_MS);
    s_state = SERVO_ST_RX;
    return 0;
}

/* ---------------- 对外接口 ---------------- */
ServoState_t Servo_Get(void)
{
    return Servo_State;
}

void Servo_Task(void)
{
    uint32_t now = HAL_GetTick();

    if (s_state == SERVO_ST_RX) {
        rx_drain();
        if ((int32_t)(now - s_deadline) < 0) return;

        char fr[24];
        uint8_t skip = 0u;
        if (s_rx_len >= s_sent_len && memcmp(s_rx, s_sent, s_sent_len) == 0) {
            skip = s_sent_len;                          /* 丢掉回显 */
        }
        if (extract_frame(s_rx, s_rx_len, skip, fr, sizeof(fr))) {
            parse_frame(fr);
        } else if (s_expect != 0u) {
            Servo_State.timeouts++;
            Servo_State.last_err = 1u;
        }

        s_state = (s_is_pmod != 0u) ? SERVO_ST_SETTLE : SERVO_ST_IDLE;
        s_hold_until = now + SERVO_MODE_SETTLE_MS;
        return;
    }

    if (s_state == SERVO_ST_SETTLE) {
        if ((int32_t)(now - s_hold_until) < 0) return;
        s_state = SERVO_ST_IDLE;
    }

    if (s_qn == 0u) return;

    ServoJob_t job = s_q[s_qh];
    s_qh = (uint8_t)((s_qh + 1u) % SERVO_QUEUE_LEN);
    s_qn--;
    Servo_State.queue_len = s_qn;

    (void)send_now(&job);
}

/* 模式不符就先插一条 PMOD；模式未知也发，舵机会先回中 */
static int ensure_mode(uint8_t id, uint8_t want)
{
    uint8_t k = (uint8_t)(id - 1u);
    uint8_t mask = (uint8_t)(1u << k);

    if ((Servo_State.mode_valid & mask) != 0u && Servo_State.mode[k] == want) {
        return 0;
    }

    char cmd[12];
    build_mode(cmd, id, want);
    int rc = enqueue(cmd, 0u, 1u);
    if (rc == 0) {
        Servo_State.mode[k] = want;                      /* 读模式时纠正 */
        Servo_State.mode_valid |= mask;
    }
    return rc;
}

int Servo_SetPos(uint8_t id, uint16_t pos, uint16_t time_ms)
{
    if (id < 1u || id > SERVO_ID_MAX) {
        Servo_State.last_err = 4u;
        return -1;
    }
    if (pos < 500u || pos > 2500u) return -1;
    if (time_ms > 9999u) time_ms = 9999u;

    if (ensure_mode(id, 1u) != 0) return -1;

    char cmd[18];
    build_move(cmd, id, pos, time_ms);
    return enqueue(cmd, 0u, 0u);
}

int Servo_SetAngle(uint8_t id, float deg, uint16_t time_ms)
{
    if (deg < 0.0f) deg = 0.0f;
    if (deg > 270.0f) deg = 270.0f;
    uint16_t pos = (uint16_t)(500.0f + deg * (2000.0f / 270.0f) + 0.5f);
    return Servo_SetPos(id, pos, time_ms);
}

int Servo_SetSpin(uint8_t id, int dir, uint16_t speed)
{
    if (id < 1u || id > SERVO_ID_MAX) {
        Servo_State.last_err = 4u;
        return -1;
    }
    if (speed == 0u) return Servo_Stop(id);
    if (speed > 500u) speed = 500u;

    uint8_t mode = (dir < 0) ? 6u : 5u;
    if (ensure_mode(id, mode) != 0) return -1;

    char cmd[18];
    build_move(cmd, id, (uint16_t)(1500u + speed), SERVO_SPIN_T);
    return enqueue(cmd, 0u, 0u);
}

int Servo_SetMode(uint8_t id, uint8_t mode)
{
    if (id < 1u || id > SERVO_ID_MAX || mode < 1u || mode > 8u) {
        Servo_State.last_err = 4u;
        return -1;
    }
    char cmd[12];
    build_mode(cmd, id, mode);
    int rc = enqueue(cmd, 0u, 1u);
    if (rc == 0) {
        Servo_State.mode[id - 1u] = mode;
        Servo_State.mode_valid |= (uint8_t)(1u << (id - 1u));
    }
    return rc;
}

/* 改 ID：总线上只能接要改的那一个舵机。from 传 0 即出厂 ID */
int Servo_SetId(uint8_t from, uint8_t to)
{
    if (from > SERVO_SCAN_MAX || to < 1u || to > SERVO_ID_MAX) {
        Servo_State.last_err = 4u;
        return -1;
    }
    char cmd[12];
    cmd[0] = '#';
    put_u3(cmd + 1, from);
    cmd[4] = 'P';
    cmd[5] = 'I';
    cmd[6] = 'D';
    put_u3(cmd + 7, to);
    cmd[10] = '!';
    cmd[11] = '\0';
    return enqueue(cmd, 1u, 0u);
}

int Servo_Stop(uint8_t id)
{
    if (id > SERVO_ID_MAX) {
        Servo_State.last_err = 4u;
        return -1;
    }

    char cmd[18];
    int rc = 0;
    if (id != 0u) {
        build_move(cmd, id, 1500u, 0u);                  /* 模式 1 回中，模式 5/6 转速归零 */
        return enqueue(cmd, 0u, 0u);
    }

    uint8_t mask = Servo_State.online_mask;
    for (uint8_t i = 0; i < SERVO_ID_MAX; i++) {
        if (mask == 0u || (mask & (uint8_t)(1u << i)) != 0u) {
            build_move(cmd, (uint8_t)(i + 1u), 1500u, 0u);
            if (enqueue(cmd, 0u, 0u) != 0) rc = -1;
        }
    }
    return rc;
}

int Servo_ReadPos(uint8_t id)
{
    if (id < 1u || id > SERVO_ID_MAX) return -1;
    char cmd[12];
    build_read(cmd, id, "RAD");
    return enqueue(cmd, 1u, 0u);
}

int Servo_ReadMode(uint8_t id)
{
    if (id < 1u || id > SERVO_ID_MAX) return -1;
    char cmd[12];
    build_read(cmd, id, "MOD");
    return enqueue(cmd, 1u, 0u);
}

int Servo_ReadStatus(uint8_t id)
{
    if (id < 1u || id > SERVO_ID_MAX) return -1;
    char cmd[12];
    build_read(cmd, id, "RTV");
    return enqueue(cmd, 1u, 0u);
}

int Servo_Raw(const char *cmd)
{
    if (cmd == 0) return -1;
    uint8_t n = (uint8_t)strlen(cmd);
    if (n < 5u || n >= (uint8_t)sizeof(s_sent)) return -1;
    return enqueue(cmd, 0u, 0u);
}

/* ---------------- 初始化 ---------------- */
/* 阻塞发一条并抓回复，只在上电探测用 */
static uint8_t blocking_cmd(const char *cmd, uint8_t id, char *out, uint8_t cap, uint32_t to_ms)
{
    uint8_t n = (uint8_t)strlen(cmd);
    char raw[40];
    uint8_t rn = 0;

    rx_flush();
    line_tx();
    if (HAL_UART_Transmit(&huart1, (uint8_t *)cmd, n, 20u) != HAL_OK) {
        line_idle();
        Servo_State.last_err = 3u;
        return 0u;
    }
    line_idle();

    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < to_ms) {               /* 收满窗口再解析 */
        uint32_t sr = huart1.Instance->SR;
        if ((sr & (USART_SR_RXNE | USART_SR_ORE)) != 0u) {
            uint8_t b = (uint8_t)(huart1.Instance->DR & 0xFFu);
            if ((sr & USART_SR_RXNE) != 0u && rn < (uint8_t)sizeof(raw)) {
                raw[rn++] = (char)b;
            }
        }
    }

    Servo_State.rx_bytes = (uint16_t)(Servo_State.rx_bytes + rn);
    if (id <= SERVO_SCAN_MAX) {
        Servo_State.probe_len[id] = rn;
    }

    uint8_t skip = 0u;
    if (rn >= n && memcmp(raw, cmd, n) == 0) skip = n;

    if (!extract_frame(raw, rn, skip, out, cap)) {
        Servo_State.timeouts++;
        return 0u;
    }
    if (id <= SERVO_SCAN_MAX) {
        Servo_State.found_mask |= (uint16_t)(1u << id);
    }
    return 1u;
}

/* 扫 0~7 号，把有应答的 ID 记进 found_mask / probe_len */
static void scan_ids(void)
{
    char cmd[12];
    char fr[24];

    for (uint8_t id = 0u; id <= SERVO_SCAN_MAX; id++) {
        build_read(cmd, id, "RAD");
        (void)blocking_cmd(cmd, id, fr, sizeof(fr), SERVO_RX_TIMEOUT_MS);
    }
}

void Servo_Init(void)
{
    memset(&Servo_State, 0, sizeof(Servo_State));
    s_qh = 0u;
    s_qt = 0u;
    s_qn = 0u;
    s_state = SERVO_ST_IDLE;
    s_rx_len = 0u;
    s_sent_len = 0u;

    line_idle();
    HAL_Delay(5);

    char cmd[12];
    char fr[24];

    scan_ids();

    /* 扫到 0 号（出厂 ID）→ 自动补到 1~4 里最小的空位，直接编号 */
    if ((Servo_State.found_mask & (uint16_t)0x0001u) != 0u) {
        uint8_t free_id = 0u;
        for (uint8_t id = 1u; id <= SERVO_ID_MAX; id++) {
            if ((Servo_State.found_mask & (uint16_t)(1u << id)) == 0u) {
                free_id = id;
                break;
            }
        }
        if (free_id != 0u) {
            cmd[0] = '#';
            put_u3(cmd + 1, 0u);
            cmd[4] = 'P';
            cmd[5] = 'I';
            cmd[6] = 'D';
            put_u3(cmd + 7, free_id);
            cmd[10] = '!';
            cmd[11] = '\0';
            (void)blocking_cmd(cmd, 0xFFu, fr, sizeof(fr), 60u);  /* 0xFF = 不计入扫描表 */
            HAL_Delay(100);                                      /* 等 ID 写进舵机内部 Flash */
            Servo_State.found_mask = 0u;
            scan_ids();
            /* 写成功才记下编号；还扫到 0 号说明没写进去 */
            if ((Servo_State.found_mask & (uint16_t)(1u << free_id)) != 0u) {
                Servo_State.id_fixed = free_id;
            }
        } else {
            Servo_State.last_err = 4u;                           /* 1~4 已占满，0 号无处安放 */
        }
    }

    /* 1~4 号有应答的，再读一次模式 */
    for (uint8_t id = 1u; id <= SERVO_ID_MAX; id++) {
        if ((Servo_State.found_mask & (uint16_t)(1u << id)) == 0u) {
            continue;
        }
        build_read(cmd, id, "MOD");
        if (blocking_cmd(cmd, id, fr, sizeof(fr), SERVO_RX_TIMEOUT_MS)) {
            parse_frame(fr);
        }
    }
}
