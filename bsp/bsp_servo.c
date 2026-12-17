//
// Created by KoiAppler on 2026/12/6.
//
// 总线舵机驱动（车端）实现，接口与协议见 bsp_servo.h
//

#include "bsp_servo.h"
#include "main.h"

#include <string.h>

extern UART_HandleTypeDef huart2;   /* CubeMX 生成，PA2 = USART2_TX（半双工） */

#define SERVO_GPIO_PORT     GPIOA
#define SERVO_GPIO_PIN      GPIO_PIN_2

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

typedef struct {
    int sent_dir;
    uint16_t sent_speed;
    uint8_t confirm_stop;
    uint8_t settling;
    uint32_t mode_sent_ms;
    uint32_t spin_sent_ms;
} KeySpinState;
static KeySpinState s_spin[SERVO_ID_MAX];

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
    USART_TypeDef *U = huart2.Instance;
    uint32_t sr;
    while (((sr = U->SR) & (USART_SR_RXNE | USART_SR_ORE)) != 0u) {
        (void)U->DR;
    }
}

static void rx_drain(void)
{
    USART_TypeDef *U = huart2.Instance;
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

static uint8_t extract_frame(const char *buf, uint8_t n, uint8_t skip,
                             char *out, uint8_t cap)
{
    uint8_t i = skip;

    while (i < n && buf[i] != '#') i++;
    if (i >= n) return 0u;

    uint8_t start = i;
    while (i < n && buf[i] != '!') {
        if (buf[i] == '#') start = i;  /* 发射期间可能只收到回显的第一个字节 */
        i++;
    }
    if (i >= n) return 0u;

    uint8_t len = (uint8_t)(i - start + 1u);
    if (len < 6u || len > (uint8_t)(cap - 1u)) return 0u;

    memcpy(out, buf + start, len);
    out[len] = '\0';
    return 1u;
}

static void parse_frame(const char *fr, uint8_t fallback_id)
{
    if (fr[0] != '#') return;

    uint8_t id;
    const char *b;

    if (fr[1] >= '0' && fr[1] <= '9' && fr[2] >= '0' && fr[2] <= '9'
        && fr[3] >= '0' && fr[3] <= '9') {
        if (fr[1] != '0' || fr[2] != '0') return;  /* 本车只有 001~004 */
        id = (uint8_t)((fr[1] - '0') * 100 + (fr[2] - '0') * 10 + (fr[3] - '0'));
        b = fr + 4;
    } else {
        id = fallback_id;
        b = fr + 1;
    }
    if (id < 1u || id > SERVO_ID_MAX) return;
    if (fallback_id != 0u && id != fallback_id) return;
    if (strncmp(b, "MOD", 3) == 0 &&
        (b[3] < '1' || b[3] > '8' || b[4] != '!')) return;

    uint8_t k = (uint8_t)(id - 1u);
    uint8_t mask = (uint8_t)(1u << k);

    Servo_State.online_mask |= mask;

    if (strncmp(b, "MOD", 3) == 0) {
        Servo_State.mode[k] = (uint8_t)(b[3] - '0');
        Servo_State.mode_valid |= mask;
    } else if (b[0] == 'P') {
        if (strlen(b) != 6u || b[5] != '!') return;
        uint16_t v = 0;
        const char *s = b + 1;
        while (*s >= '0' && *s <= '9') {
            v = (uint16_t)(v * 10u + (uint16_t)(*s - '0'));
            s++;
        }
        if (*s != '!' || v < 500u || v > 2500u) return;
        Servo_State.pos[k] = v;
        Servo_State.pos_valid |= mask;
    } else if (b[0] == 'T') {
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
    /* 单线发送期间关接收，避免自身回显占住 DR，使紧随其后的模式回复溢出。 */
    if (j->expect) CLEAR_BIT(huart2.Instance->CR1, USART_CR1_RE);
    HAL_StatusTypeDef st = HAL_UART_Transmit(&huart2, (uint8_t *)j->cmd, n, 20u);
    if (j->expect) SET_BIT(huart2.Instance->CR1, USART_CR1_RE);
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

ServoState_t Servo_Get(void)
{
    return Servo_State;
}

void Servo_Task(void)
{
    uint32_t now = HAL_GetTick();

    if (s_state == SERVO_ST_RX) {
        rx_drain();
        uint8_t expired = (int32_t)(now - s_deadline) >= 0;
        if (!expired && (!s_expect || !s_rx_len || s_rx[s_rx_len - 1u] != '!')) return;

        char fr[24];
        uint8_t skip = 0u;
        if (s_rx_len >= s_sent_len && memcmp(s_rx, s_sent, s_sent_len) == 0) {
            skip = s_sent_len;                          /* 丢掉回显 */
        }
        if (extract_frame(s_rx, s_rx_len, skip, fr, sizeof(fr))) {
            /* 回复里可能不带 ID，用刚发出去那条指令的 ID 兜底 */
            uint8_t asked = 0u;
            if (s_sent_len >= 4u && s_sent[0] == '#' &&
                s_sent[1] >= '0' && s_sent[1] <= '9' &&
                s_sent[2] >= '0' && s_sent[2] <= '9' &&
                s_sent[3] >= '0' && s_sent[3] <= '9') {
                asked = (uint8_t)((s_sent[1] - '0') * 100 +
                                  (s_sent[2] - '0') * 10 +
                                  (s_sent[3] - '0'));
            }
            uint16_t frames_before = Servo_State.frames;
            parse_frame(fr, asked);
            if (!expired && Servo_State.frames == frames_before) return;
        } else if (!expired) {
            return; /* 可能只有回显，继续等实际回复。 */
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
        Servo_State.mode[k] = want;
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
    if (from > SERVO_ID_MAX || to < 1u || to > SERVO_ID_MAX) {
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
    int result = enqueue(cmd, 1u, 0u);
    if (result == 0) Servo_State.pos_valid &= (uint8_t)~(1u << (id - 1u));
    return result;
}

int Servo_ReadMode(uint8_t id)
{
    if (id < 1u || id > SERVO_ID_MAX) return -1;
    char cmd[12];
    build_read(cmd, id, "MOD");
    return enqueue(cmd, 1u, 0u);
}

/* 启动时连续收字节，避免主循环 9ms 延时丢失 115200 波特率的短回复。 */
static int run_boot_job(void)
{
    Servo_State.last_err = 0u;
    do {
        Servo_Task();
    } while (s_state == SERVO_ST_RX);
    return Servo_State.last_err;
}

uint8_t Servo_IsIdle(void)
{
    return s_qn == 0u && s_state == SERVO_ST_IDLE;
}

uint8_t Servo_ReadBootMode(uint8_t id)
{
    if (id < 1u || id > SERVO_ID_MAX || !Servo_IsIdle()) {
        return 0u;
    }
    uint8_t mask = (uint8_t)(1u << (id - 1u));
    Servo_State.mode_valid &= (uint8_t)~mask;
    if (Servo_ReadMode(id) != 0 || run_boot_job() != 0 ||
        (Servo_State.mode_valid & mask) == 0u) return 0u;

    return Servo_State.mode[id - 1u];
}

uint8_t Servo_TryBootAngle(uint8_t id, float deg, uint16_t time_ms)
{
    uint8_t mode = Servo_ReadBootMode(id);
    if (mode != 1u) return mode;
    /* 已读回模式 1，ensure_mode 会直接放行，避免重复 PMOD 触发回中。 */
    if (Servo_SetAngle(id, deg, time_ms) != 0 || run_boot_job() != 0) return 0u;
    return mode;
}

uint16_t Servo_ReadPositionSync(uint8_t id)
{
    if (!Servo_IsIdle() || Servo_ReadPos(id) != 0 || run_boot_job() != 0) return 0u;
    return (Servo_State.pos_valid & (1u << (id - 1u))) ? Servo_State.pos[id - 1u] : 0u;
}

int Servo_SendPositionAngleSync(uint8_t id, float deg, uint16_t time_ms)
{
    if (id < 1u || id > SERVO_ID_MAX || !Servo_IsIdle()) return -1;
    uint8_t index = id - 1u;
    if (!(Servo_State.mode_valid & (1u << index)) || Servo_State.mode[index] != 1u) return -1;
    if (Servo_SetAngle(id, deg, time_ms) != 0 || run_boot_job() != 0) return -1;
    return 0;
}

/* 长按只保留最新意图，避免松键后执行队列中残留的旋转命令。
 * 模式切换的等待只作用于该 ID，期间其他舵机仍能收停转指令。 */
int Servo_UpdateKeySpin(uint8_t id, int dir, uint16_t speed, uint16_t turns, uint32_t resend_ms)
{
    if (id < 1u || id > SERVO_ID_MAX) return 0;
    uint8_t index = id - 1u;
    KeySpinState *spin = &s_spin[index];
    if (!Servo_IsIdle()) return spin->sent_dir;

    ServoJob_t job = {0};
    if (speed == 0u || turns == 0u || turns > 9999u) dir = 0;
    if (spin->sent_dir != 0 && dir != spin->sent_dir) {
        build_move(job.cmd, id, 1500u, 0u);
        if (send_now(&job) == 0) {
            spin->sent_dir = 0;
            spin->confirm_stop = 1u;
            spin->spin_sent_ms = HAL_GetTick();
        }
        return spin->sent_dir;
    }
    uint32_t now = HAL_GetTick();
    if (dir == 0) {
        /* 控制帧无应答，松杆后补发一次零速。 */
        if (spin->confirm_stop && now - spin->spin_sent_ms >= 20u) {
            build_move(job.cmd, id, 1500u, 0u);
            if (send_now(&job) == 0) spin->confirm_stop = 0u;
        }
        return 0;
    }
    if (spin->settling && now - spin->mode_sent_ms < SERVO_MODE_SETTLE_MS) return 0;
    if (spin->settling) {
        spin->settling = 0u;
        (void)Servo_ReadBootMode(id);
        return 0;
    }
    uint8_t mask = (uint8_t)(1u << index);
    if (!(Servo_State.mode_valid & mask) || Servo_State.mode[index] != SERVO_SIGNED_SPIN_MODE) {
        build_mode(job.cmd, id, SERVO_SIGNED_SPIN_MODE);
        if (send_now(&job) == 0) {
            spin->settling = 1u;
            spin->mode_sent_ms = HAL_GetTick();
            Servo_State.mode_valid &= (uint8_t)~mask;
        }
        return 0;
    }
    if (speed > 500u) speed = 500u;
    uint32_t due_ms = spin->sent_speed == speed ? resend_ms : 20u;
    if (spin->sent_dir != 0 && now - spin->spin_sent_ms < due_ms) return spin->sent_dir;
    build_move(job.cmd, id, (uint16_t)(dir > 0 ? 1500 + speed : 1500 - speed), turns);
    if (send_now(&job) == 0) {
        spin->sent_dir = dir;
        spin->sent_speed = speed;
        spin->spin_sent_ms = HAL_GetTick();
        spin->confirm_stop = 0u;
    }
    return spin->sent_dir;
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
void Servo_Init(void)
{
    memset(&Servo_State, 0, sizeof(Servo_State));
    memset(s_spin, 0, sizeof(s_spin));
    s_qh = 0u;
    s_qt = 0u;
    s_qn = 0u;
    s_state = SERVO_ST_IDLE;
    s_expect = 0u;
    s_is_pmod = 0u;
    s_deadline = 0u;
    s_hold_until = 0u;
    s_rx_len = 0u;
    s_sent_len = 0u;

    line_idle();
    HAL_Delay(5);
}
