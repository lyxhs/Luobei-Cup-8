//
// Created by KoiAppler on 2026/11/20.
//

#include "components_Task.h"
#include "components_Tracking_PID.h"
#include "bsp_Grayscale.h"

#include <stdint.h>
#include <stddef.h>     /* NULL */
#include <string.h>

/* 行为参数 */
static float s_line_vx;       /* 循迹前进速度 m/s */

static float s_turn_wz_def;   /* 默认角速度 rad/s */
static float s_turn_time_def; /* 默认时长（约90°）秒 */
static float s_turn_to_def;   /* 默认安全超时秒数 */

static float s_turn_wz;       /* 本次转弯角速度（正值，方向由 left 决定） */
static float s_turn_time;     /* 本次转弯时长秒 */
static float s_turn_timeout;  /* 本次转弯安全超时秒数 */

static TaskState_t s_state = TASK_LINE_FOLLOW;
static float s_turn_timer = 0.0f;   /* 转弯已持续时间/秒 */
static int s_turn_delay_time = 0;
static uint8_t s_turn_confirm = 0U; /* 路口确认计数，防正常压线误触发 */
static uint8_t s_turn_arm = 1U;     /* 已废弃：转弯不再要求先压中线，保留只为兼容旧状态复位 */
static uint8_t s_arm_count = 0U;    /* 同上，废弃 */
static uint16_t s_all_block_ms = 0U;/* 见过 ALL 之后的封锁剩余时间，期间禁止起转 */
static float   s_turn_min_s = 0.0f; /* 转弯最短时间：这段时间旧线还会扫过中间探头 */
static uint8_t s_turn_on_cnt = 0U;  /* 转弯中"中间探头重新压线"的连续拍数 */
static uint16_t s_lost_ms = 0U;     /* 连续丢线毫秒数 */

static void Task_ExitTurn(void);

static TaskMissionCfg_t s_mission_cfg;
static uint8_t  s_mission_enabled = 0U;
static float    s_track_gain = 2.2f;      /* 灰度偏移 -> 角速度，Task_MissionConfig 覆盖 */
static uint8_t  s_turn_confirm_n = 8U;    /* 判"线拐到一侧"的确认拍数，同上 */
static TaskPhase_t s_phase = TASK_PHASE_ROUTE_SELECT;
static uint16_t s_phase_cnt = 0U;   /* 阶段内标记确认计数 */
static uint8_t  s_route_ready = 0U;
static uint16_t s_phase_ms = 0U;    /* 当前阶段已持续毫秒 */
static uint8_t  s_route_side = 0U;  /* 0 = 红方，1 = 蓝方（只翻转选路方向） */
static uint8_t  s_light_armed = 0U; /* 1 = 红绿灯闸门解锁 */

/* 转弯结束后要进入的阶段（-1 表示保持当前阶段） */
static TaskPhase_t s_turn_next_phase = TASK_PHASE_ROUTE_RUN;
static uint8_t  s_turn_has_next = 0U;

static TaskCircleCfg_t s_circle_cfg;
static uint8_t  s_circle_enabled = 0U;
static TaskCircleState_t s_circle_state = CIRCLE_ARMED;
static uint8_t  s_boost_done = 0U;
static uint16_t s_boost_base = 0U;

/* 原地保持（红绿灯停车）：1 = 冻结状态机，输出零速度 */
static uint8_t  s_hold = 0U;

void set_Vx(float vx) {
    s_line_vx = vx;
}

static void Task_CircleReset(void) {
    s_circle_state = CIRCLE_ARMED;
}

void Task_Init(float line_vx, float turn_wz, float turn_time_s, float turn_timeout_s) {
    s_line_vx      = line_vx;
    s_turn_wz_def  = turn_wz;
    s_turn_time_def = turn_time_s;
    s_turn_to_def  = turn_timeout_s;
    s_turn_wz      = s_turn_wz_def;
    s_turn_time    = s_turn_time_def;
    s_turn_timeout = s_turn_to_def;
    s_state = TASK_LINE_FOLLOW;
    s_turn_timer = 0.0f;
    s_turn_delay_time = 0;
    s_turn_confirm = 0U;
    s_turn_arm = 1U;
    s_arm_count = 0U;
    s_turn_on_cnt = 0U;
    s_lost_ms = 0U;
    s_all_block_ms = 0U;

    Task_CircleReset();
    s_phase = TASK_PHASE_ROUTE_SELECT;
    s_phase_cnt = 0U;
    s_phase_ms = 0U;
    s_route_ready = 0U;
    s_light_armed = 0U;
    s_turn_has_next = 0U;
    s_boost_done = 0U;
    s_boost_base = 0U;
    s_hold = 0U;

    Tracking_PID_Reset();
    BSP_Gray_TurnCountClear();
}

void Task_SetSide(uint8_t side) {
    s_route_side = (side != 0U) ? 1U : 0U;
}

uint8_t Task_GetSide(void) {
    return s_route_side;
}

uint8_t Task_GetLightArmed(void) {
    return s_light_armed;
}

uint16_t Task_GetPhaseMs(void) {
    return s_phase_ms;
}

/* 切阶段：清掉阶段内的确认计数和转弯武装，避免上一阶段的图案带过来 */
static void Task_SetPhase(TaskPhase_t ph) {
    s_phase = ph;
    s_phase_cnt = 0U;
    s_phase_ms = 0U;
    s_turn_confirm = 0U;
    s_turn_arm = 0U;
    s_arm_count = 0U;
    if (ph == TASK_PHASE_CIRCLE || ph == TASK_PHASE_FINISH) {
        s_light_armed = 1U;   /* 过了汇合点就是隧道在望，红绿灯可以开始拦车 */
    }
    if (ph == TASK_PHASE_FINISH) {
        s_boost_base = (uint16_t)BSP_Gray_TurnCountGet();   /* 出圈后再转一个直角才提速 */
        s_boost_done = 0U;
    }
}

int Task_CircleConfig(const TaskCircleCfg_t *cfg) {
    if (cfg == NULL) {
        s_circle_enabled = 0U;
        memset(&s_circle_cfg, 0, sizeof(s_circle_cfg));
        Task_CircleReset();
        return -1;
    }

    s_circle_cfg = *cfg;
    s_circle_enabled = 1U;
    Task_CircleReset();
    return 0;
}

int Task_MissionConfig(const TaskMissionCfg_t *cfg) {
    if (cfg == NULL || cfg->route < 1U || cfg->route > 3U || cfg->confirm_n == 0U) {
        s_mission_enabled = 0U;
        memset(&s_mission_cfg, 0, sizeof(s_mission_cfg));
        s_track_gain = 2.2f;
        s_turn_confirm_n = 8U;
        s_phase = TASK_PHASE_ROUTE_SELECT;
        s_phase_cnt = 0U;
        s_phase_ms = 0U;
        s_route_ready = 0U;
        s_light_armed = 0U;
        s_turn_has_next = 0U;
        s_boost_done = 0U;
        s_boost_base = 0U;
        return -1;
    }

    s_mission_cfg = *cfg;
    s_mission_enabled = 1U;
    s_track_gain = (cfg->track_gain > 0.0f) ? cfg->track_gain : 2.2f;
    s_turn_confirm_n = (cfg->turn_confirm_n > 0U) ? cfg->turn_confirm_n : 8U;
    s_phase = TASK_PHASE_ROUTE_SELECT;
    s_phase_cnt = 0U;
    s_phase_ms = 0U;
    s_route_ready = 0U;
    s_light_armed = 0U;
    s_turn_has_next = 0U;
    s_boost_done = 0U;
    s_boost_base = 0U;
    return 0;
}

/* 未启用阶段机（参数注入失败）时的兜底：绕圈期间禁止普通直角转弯 */
static int Task_Circle_SuppressTurn(void) {
    if (s_circle_state == CIRCLE_HOLD || s_circle_state == CIRCLE_RUN) {
        return 1;
    }
    return 0;
}

static int Task_CirclePhaseActive(void) {
    if (!s_mission_enabled) {
        return 1;
    }
    return (s_phase == TASK_PHASE_CIRCLE);
}

/* 通用直角转弯判据在哪些阶段开放。
 * 选路/端点/出圈这几个转向由阶段机自己发起（带目标阶段），通用判据只在下面这些阶段生效：
 *   FINISH  ：出圈后，直角弯交给通用判据
 *   CHANNEL ：折线/直通道
 *   ROUTE_* ：只对 2 号路开放——2 号路是直行穿分岔，路口前后都靠自己找直角；
 *             1/3 号路在检测到分岔之前必须闭嘴，否则会把路口图案当成直角抢转。 */
static int Task_TurnLogicEnabled(void) {
    if (!s_mission_enabled) {
        return !Task_Circle_SuppressTurn();
    }
    if (s_phase == TASK_PHASE_FINISH) {
        return 1;
    }
    if (s_phase == TASK_PHASE_CHANNEL) {
        if (s_mission_cfg.route == 2U) {
            return 1;      /* 中间通道是阶梯直角，必须原地转，纯 PID 会直接冲过去 */
        }
        return (s_mission_cfg.channel_turn != 0U) ? 1 : 0;
    }
    if (s_phase == TASK_PHASE_ROUTE_SELECT || s_phase == TASK_PHASE_ROUTE_RUN) {
        return (s_mission_cfg.route == 2U) ? 1 : 0;
    }
    return 0;              /* CIRCLE 等阶段始终关闭，避免抢转 */
}

static void Task_StartTurnEx(int left, float wz, float time_s) {
    float margin = s_turn_to_def - s_turn_time_def;

    s_turn_wz   = (wz > 0.0f)     ? wz     : s_turn_wz_def;
    s_turn_time = (time_s > 0.0f) ? time_s : s_turn_time_def;

    s_turn_timeout = s_turn_time + margin;
    if (s_turn_timeout <= s_turn_time) {
        s_turn_timeout = s_turn_time + 0.5f;
    }

    s_turn_confirm = 0U;
    s_turn_arm = 0U;
    s_turn_delay_time = (int)s_mission_cfg.turn_delay_n;
    s_turn_timer = 0.0f;
    s_turn_min_s = s_turn_time * 0.9f;   /* 名义转角的 90% 之前，旧线还在探头下，不判上线 */
    s_turn_on_cnt = 0U;
    Tracking_PID_Reset();
    if (left) {
        s_state = TASK_TURN_LEFT;
    }else {
        s_state = TASK_TURN_RIGHT;
    }
}

static void Task_StartTurn(int left) {
    Task_StartTurnEx(left, 0.0f, 0.0f);
}

/* 发起一次转向，转完自动切到 next 阶段 */
static void Task_TurnTo(int left, TaskPhase_t next) {
    s_turn_next_phase = next;
    s_turn_has_next = 1U;
    Task_StartTurn(left);
}

/* 路线号 -> 分岔横线处向左还是向右。红方 1 左 / 3 右，蓝方整体镜像。
 * 返回 -1 表示路线 2（直行穿过分岔）。 */
static int Task_RouteTurnLeft(void) {
    if (s_mission_cfg.route == 1U) {
        return (s_route_side == 0U) ? 1 : 0;
    }
    if (s_mission_cfg.route == 3U) {
        return (s_route_side == 0U) ? 0 : 1;
    }
    return -1;
}

/* 全黑连续确认：够 need 拍返回 1 */
static int Task_JunctionSeen(TaskGrayState_t gray, uint16_t need) {
    if (gray == TaskGray_All) {
        if (s_phase_cnt < 65535U) { s_phase_cnt++; }
    } else {
        s_phase_cnt = 0U;
    }
    return (s_phase_cnt >= need) ? 1 : 0;
}

/* 中间三路黑 + 两端白，连续确认：够 need 拍返回 1。
 * 2 号路判汇合点用（不是五路全黑，也不是"中间三路不管两端"）。 */
static int Task_MidThreeSeen(uint16_t need) {
    if (BSP_Gray_MidThree()) {
        if (s_phase_cnt < 65535U) { s_phase_cnt++; }
    } else {
        s_phase_cnt = 0U;
    }
    return (s_phase_cnt >= need) ? 1 : 0;
}

/* 出圈转向：配置值按红方给，蓝方镜像 */
static int Task_CircleExitLeft(void) {
    int left = (s_circle_cfg.exit_dir != 0U) ? 1 : 0;
    return (s_route_side != 0U) ? (left != 0 ? 0 : 1) : left;
}

/* 到达汇合点：进 CIRCLE 阶段，按配置决定要不要先转 90° 进入绕行方向 */
static void Task_CircleEnter(void) {
    int left;

    s_circle_state = CIRCLE_RUN;
    Tracking_PID_Reset();
    Task_SetPhase(TASK_PHASE_CIRCLE);

    if (s_circle_cfg.orbit_turn == 0U) {
        return;
    }
    left = (s_circle_cfg.orbit_dir != 0U) ? 1 : 0;
    if (s_route_side != 0U) {
        left = (left != 0 ? 0 : 1);
    }
    Task_TurnTo(left, TASK_PHASE_CIRCLE);
}

static void Task_Phase_Tick(float dt, TaskGrayState_t gray) {
    if (!s_mission_enabled) {
        return;
    }

    if (s_phase_ms < 60000U) {
        s_phase_ms = (uint16_t)(s_phase_ms + (uint16_t)(dt * 1000.0f));
    }

    switch (s_phase) {

    case TASK_PHASE_ROUTE_SELECT: {
        int left;

        if (s_route_ready == 0U) {           /* 先离开起跑直线，避免把起跑格当分岔 */
            if (gray != TaskGray_All) {
                s_route_ready = 1U;
            }
            s_phase_cnt = 0U;
            break;
        }
        if (!Task_JunctionSeen(gray, s_mission_cfg.confirm_n)) {
            break;
        }

        s_phase_cnt = 0U;
        left = Task_RouteTurnLeft();
        if (left >= 0) {
            Task_TurnTo(left, TASK_PHASE_ROUTE_RUN);   /* 路线 1/3：先拐上横线 */
        } else {
            Task_SetPhase(TASK_PHASE_CHANNEL);         /* 路线 2：直行穿过分岔 */
        }
        break;
    }

    case TASK_PHASE_ROUTE_RUN:
        if (s_phase_ms < s_mission_cfg.corner_guard_ms) {   /* 刚转完还在拐角图案上 */
            s_phase_cnt = 0U;
            break;
        }
        if (gray == TaskGray_TurnLeft || gray == TaskGray_TurnRight) {
            if (s_phase_cnt < 65535U) { s_phase_cnt++; }
        } else {
            s_phase_cnt = 0U;
        }
        if (s_phase_cnt >= s_mission_cfg.confirm_n) {
            s_phase_cnt = 0U;
            /* 线往哪边拐就往哪边转，这是车身坐标，不做红蓝镜像 */
            Task_TurnTo((gray == TaskGray_TurnLeft) ? 1 : 0, TASK_PHASE_CHANNEL);
        }
        break;

    case TASK_PHASE_CHANNEL:
        if (s_phase_ms < s_mission_cfg.channel_min_ms) {
            s_phase_cnt = 0U;
            break;
        }
        /* 汇合点：中间三路黑 + 两端白，连续确认够拍就进圈 */
        if (Task_MidThreeSeen(s_mission_cfg.channel_enter_n)) {
            s_phase_cnt = 0U;
            Task_CircleEnter();
        }
        break;

    case TASK_PHASE_CIRCLE:
        if (s_phase_ms >= s_circle_cfg.max_loop_ms) {
            s_circle_state = CIRCLE_DONE;         /* 兜底出圈：绕太久 */
            s_phase_cnt = 0U;
            Task_TurnTo(Task_CircleExitLeft(), TASK_PHASE_FINISH);
            break;
        }
        if (s_phase_ms < s_circle_cfg.min_loop_ms) {
            break;
        }
        if (Task_JunctionSeen(gray, s_circle_cfg.junction_n)) {
            s_circle_state = CIRCLE_DONE;         /* 绕满一圈又回到汇合点 */
            s_phase_cnt = 0U;
            Task_TurnTo(Task_CircleExitLeft(), TASK_PHASE_FINISH);
        }
        break;

    case TASK_PHASE_FINISH:
        if (!s_boost_done && BSP_Gray_TurnCountGet() > (int)s_boost_base) {
            s_boost_done = 1U;
            if (s_mission_cfg.finish_vx > 0.0f) {
                set_Vx(s_mission_cfg.finish_vx);
            }
        }
        break;

    default:
        break;
    }
}

static void Task_ExitTurn(void) {
    s_state = TASK_LINE_FOLLOW;
    s_turn_confirm = 0U;
    s_turn_arm = 0U;
    s_arm_count = 0U;
    s_turn_on_cnt = 0U;
    s_lost_ms = 0U;
    Tracking_PID_Reset();
    BSP_Gray_TurnCountAdd();

    if (s_turn_has_next != 0U) {
        s_turn_has_next = 0U;
        Task_SetPhase(s_turn_next_phase);
    }
}

BodyVel_t Task_Update(float dt, TaskGrayState_t gray, float gray_weight,
                      GrayCirclePattern_t circle_pattern) {
    BodyVel_t out = { 0.0f, 0.0f, 0.0f };

    (void)circle_pattern;   /* 新阶段机按"全黑汇合点"判圆，不再用切点特征 */

    if (s_hold != 0U) {
        return out;
    }

    if (s_state == TASK_LINE_FOLLOW) {
        Task_Phase_Tick(dt, gray);
    }

    switch (s_state) {

    case TASK_LINE_FOLLOW:
        /* 丢线统计：连续看不到黑线就停车保护，避免 PID 输出 0 之后一路直冲进白区 */
        if (BSP_Gray_AnyBlack()) {
            s_lost_ms = 0U;
        } else if (s_lost_ms < 60000U) {
            s_lost_ms = (uint16_t)(s_lost_ms + (uint16_t)(dt * 1000.0f));
        }

        if (s_circle_state == CIRCLE_HOLD) {
            break;
        }

        out.vx = s_line_vx;
        out.wz = Tracking_PID_Calc(0, gray_weight, dt) * s_track_gain;

        if (s_mission_cfg.lost_stop_ms != 0U && s_lost_ms >= s_mission_cfg.lost_stop_ms) {
            out.vx = 0.0f;
            out.wz = 0.0f;
            break;
        }

        /* 横线（ALL）刚扫过的一段时间内禁止起转。
         * 穿过横线时"进入"和"离开"都会出现短暂的四路黑，正好命中拐线图案；
         * 直角弯（L 形）不会出现 ALL，所以不受这条影响。
         * 注意：1/3 号路在分岔处"看到 ALL 就转弯"是阶段机 Task_TurnTo() 发起的，
         * 不走下面这段通用判据，所以这条封锁不会妨碍它们拐上横线。 */
        if (gray == TaskGray_All) {
            s_all_block_ms = s_mission_cfg.all_block_ms;
        } else if (s_all_block_ms > 0U) {
            uint16_t step = (uint16_t)(dt * 1000.0f);
            s_all_block_ms = (s_all_block_ms > step)
                           ? (uint16_t)(s_all_block_ms - step) : 0U;
        }

        if (!Task_TurnLogicEnabled()) {
            s_turn_confirm = 0U;
            s_turn_arm = 0U;
            s_arm_count = 0U;
            break;
        }

        /* 转弯判据不再要求"先压中线"再武装。
         * 实际动作是：先直行 turn_delay_n 拍越过路口，再原地转 90°，
         * 所以只需要"线连续拐到一侧"这一个条件，不再看 BSP_Gray_OnLine()
         * （线宽/车身歪一点就会让 OnLine 凑不满，导致一次都不转）。 */
        if (s_all_block_ms == 0U &&
            (gray == TaskGray_TurnLeft || gray == TaskGray_TurnRight)) {
            if (s_turn_confirm < s_turn_confirm_n) {
                s_turn_confirm++;
            }
        } else {
            s_turn_confirm = 0U;
        }

        if (s_turn_confirm >= s_turn_confirm_n) {
            Task_StartTurn(gray == TaskGray_TurnLeft);
        }
        break;

    case TASK_TURN_LEFT:
    case TASK_TURN_RIGHT: {
        int is_left = (s_state == TASK_TURN_LEFT) ? 1 : 0;

        s_turn_timer += dt;

        if (s_turn_timer > s_turn_timeout) {
            /* 超时不再永久锁死：回到循迹继续走，交给丢线保护兜底。
             * 原来进 TASK_STOP 之后没有任何退出路径，一次转弯失败整场就结束了。 */
            s_state        = TASK_LINE_FOLLOW;
            s_turn_confirm = 0U;
            s_turn_arm     = 0U;
            s_arm_count    = 0U;
            s_turn_on_cnt  = 0U;
            s_lost_ms      = 0U;
            Tracking_PID_Reset();
            if (s_turn_has_next != 0U) {   /* 阶段机发起的转向：照样推进到下一阶段 */
                s_turn_has_next = 0U;
                Task_SetPhase(s_turn_next_phase);
            }
            out.vx = s_line_vx;
            out.wz = 0.0f;
            break;
        }

        if (s_turn_delay_time > 0) {  /* 进弯前先直行一点，越过拐角图案 */
            out.vx = s_line_vx;
            s_turn_delay_time -= 1;
            break;
        }

        out.wz = is_left ? s_turn_wz : -s_turn_wz;

        if (s_mission_cfg.turn_creep_vx <= 0.0f) {   /* 原地转：只按时间结束 */
            out.vx = 0.0f;
            if (s_turn_timer > s_turn_time) {
                Task_ExitTurn();
            }
            break;
        }

        /* 边走边转：探头扫过一段弧，转到新线上才结束，不依赖转角时间的精确性 */
        out.vx = s_mission_cfg.turn_creep_vx;

        if (s_turn_timer < s_turn_min_s) {
            s_turn_on_cnt = 0U;
            break;
        }
        if (BSP_Gray_OnLine()) {
            if (s_turn_on_cnt < 255U) {
                s_turn_on_cnt++;
            }
            if (s_turn_on_cnt >= s_mission_cfg.turn_on_n) {
                Task_ExitTurn();
            }
        } else {
            s_turn_on_cnt = 0U;
        }
        break;
    }

    case TASK_STOP:
    default:
        break;
    }

    return out;
}

TaskState_t Task_GetState(void) {
    return s_state;
}

GrayWeightMode_t Task_GetWeightMode(void) {
    if (!s_circle_enabled || !Task_CirclePhaseActive()) {
        return Gray_WeightMode_Straight;
    }
    if (s_phase == TASK_PHASE_CIRCLE) {
        return Gray_WeightMode_Circle;
    }
    return Gray_WeightMode_Straight;
}

TaskCircleState_t Task_GetCircleState(void) {
    return s_circle_state;
}

TaskPhase_t Task_GetPhase(void) {
    return s_phase;
}

uint8_t Task_GetRoute(void) {
    return s_mission_enabled ? s_mission_cfg.route : 0U;
}

int Task_SetRoute(uint8_t route) {
    if (!s_mission_enabled || route < 1U || route > 3U) {
        return -1;
    }
    if (s_phase != TASK_PHASE_ROUTE_SELECT) {
        return -1;
    }
    s_mission_cfg.route = route;
    s_phase_cnt = 0U;
    return 0;
}

void Task_SetHold(uint8_t hold) {
    s_hold = (hold != 0U) ? 1U : 0U;
}

uint8_t Task_GetHold(void) {
    return s_hold;
}
