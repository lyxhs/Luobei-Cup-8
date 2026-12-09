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

/* 转弯参数：_def 是 app_config.h 注入的默认值，随时可被单次转弯覆盖。
 * 每次 Task_StartTurnEx() 都会重新算一遍本次生效的 wz / time / timeout，
 * 所以某一次改过的值不会留到下一次转弯。 */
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
static uint8_t s_turn_arm = 1U;     /* 转弯后重新武装：看到正常线才允许下一次 */
static uint8_t s_arm_count = 0U;

static void Task_ExitTurn(void);

static TaskMissionCfg_t s_mission_cfg;
static uint8_t  s_mission_enabled = 0U;
static TaskPhase_t s_phase = TASK_PHASE_ROUTE_SELECT;
static uint16_t s_phase_cnt = 0U;   /* 阶段内标记确认计数 */
static uint16_t s_phase_ms = 0U;    /* 当前阶段已持续毫秒 */
static uint8_t  s_route_ready = 0U;
static uint8_t  s_route_side = 0U;  /* 0 = 红方，1 = 蓝方（只翻转选路方向） */
static uint8_t  s_light_armed = 0U; /* 1 = 红绿灯闸门解锁 */

static TaskCircleCfg_t s_circle_cfg;
static uint8_t  s_circle_enabled = 0U;
static TaskCircleState_t s_circle_state = CIRCLE_ARMED;
static int      s_circle_prev_tan = 0;  /* 上一拍是否为分开图案（做上升沿检测） */
static uint8_t  s_circle_splits = 0U;   /* 当前阶段已数到几次"分开" */
static uint8_t  s_circle_tan_total = 0U;/* 全程累计切线个数（进圈+出圈，不随阶段清零） */
static uint8_t  s_circle_tan_base = 0U; /* 进圈完成时的切线数：出口 = 在此基础上再数 N 个 */
static uint8_t  s_after_circle = 0U;    /* 1 = 刚出圈、还没到下一个直角弯：用 After 权重表 */
static float    s_circle_arm_ms = 0.0f; /* 第 1 次"分开"之后累计的毫秒数（假分开超时用） */
static float    s_circle_ms = 0.0f;     /* 进入 RUN 之后累计的毫秒数 */
/* 注意：原地转弯期间扫到的"分开"图案一律不计。
 * 原地旋转时车没有前进，传感器是在同一位置来回扫，容易刷出假边沿；
 * 把它记下来再补交会导致"第一个切点就停"（多记一次）。 */
/* 出圈后再转一个直角弯就提速：进入 FINISH 时记下当时的转弯计数，
 * 之后只要计数涨了（= 转完一个弯），就把前进速度换成 finish_vx。 */
static uint8_t  s_boost_done = 0U;
static uint16_t s_boost_base = 0U;

/* 原地保持（等号码牌 / 红绿灯）：1 = 冻结状态机，输出零速度 */
static uint8_t  s_hold = 0U;

void set_Vx(float vx) {
    s_line_vx = vx;
}

/* 车身坐标的左右取反：蓝方场地整体镜像，选路方向跟着反 */
static int Task_MirrorLeft(int left) {
    if (s_route_side == 0U) {
        return left;
    }
    return (left != 0) ? 0 : 1;
}

/* 灰度图案的左右取反：同样的物理拐角，蓝方看起来是相反的图案。
 * 只翻转 TurnLeft/TurnRight，其它（Straight/All/Lost）保持不变。 */
static TaskGrayState_t Task_MirrorGray(TaskGrayState_t g) {
    if (s_route_side == 0U) {
        return g;
    }
    if (g == TaskGray_TurnLeft) {
        return TaskGray_TurnRight;
    }
    if (g == TaskGray_TurnRight) {
        return TaskGray_TurnLeft;
    }
    return g;
}

static void Task_CircleReset(void) {
    s_circle_state = CIRCLE_ARMED;   /* 不再需要等前置直角弯，上电即武装 */
    s_circle_prev_tan = 0;
    s_circle_splits = 0U;
    s_circle_tan_total = 0U;         /* 复位全程切线计数：进圈重新从第 1 次开始 */
    s_circle_tan_base = 0U;
    s_after_circle = 0U;
    s_circle_arm_ms = 0.0f;
    s_circle_ms = 0.0f;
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

    Task_CircleReset();
    s_phase = TASK_PHASE_ROUTE_SELECT;
    s_phase_cnt = 0U;
    s_phase_ms = 0U;
    s_route_ready = 0U;
    s_light_armed = 0U;
    s_boost_done = 0U;
    s_boost_base = 0U;
    s_hold = 0U;

    Tracking_PID_Reset();
    BSP_Gray_TurnCountClear();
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
        s_phase = TASK_PHASE_ROUTE_SELECT;
        s_phase_cnt = 0U;
        s_phase_ms = 0U;
        s_route_ready = 0U;
        s_light_armed = 0U;
        s_boost_done = 0U;
        s_boost_base = 0U;
        return -1;
    }

    s_mission_cfg = *cfg;
    s_mission_enabled = 1U;
    s_phase = TASK_PHASE_ROUTE_SELECT;
    s_phase_cnt = 0U;
    s_phase_ms = 0U;
    s_route_ready = 0U;
    s_light_armed = 0U;
    s_boost_done = 0U;
    s_boost_base = 0U;
    return 0;
}

int Task_SetRoute(uint8_t route) {
    if (route < 1U || route > 3U) {
        return -1;
    }
    s_mission_cfg.route = route;
    s_phase = TASK_PHASE_ROUTE_SELECT;
    s_phase_cnt = 0U;
    s_phase_ms = 0U;
    s_route_ready = 0U;
    s_turn_confirm = 0U;
    s_turn_arm = 1U;
    s_arm_count = 0U;
    return 0;
}

void Task_SetSide(uint8_t side) {
    s_route_side = (side != 0U) ? 1U : 0U;
}

uint8_t Task_GetSide(void) {
    return s_route_side;
}

void Task_SetHold(uint8_t hold) {
    s_hold = (hold != 0U) ? 1U : 0U;
}

uint8_t Task_GetHold(void) {
    return s_hold;
}

uint8_t Task_GetLightArmed(void) {
    return s_light_armed;
}

uint16_t Task_GetPhaseMs(void) {
    return s_phase_ms;
}

/* 切点上升沿检测。每拍都要调（包括原地转弯期间），
 * 这样转弯结束后的第一拍不会凭空产生一个假边沿。 */
static int Circle_TangentEdge(GrayCirclePattern_t pat) {
    if (!s_circle_enabled) {
        return 0;
    }
    int tan = (pat == Gray_Circle_Tangent) ? 1 : 0;
    int rise = (tan && !s_circle_prev_tan) ? 1 : 0;
    s_circle_prev_tan = tan;
    if (rise && s_circle_tan_total < 255U) {
        s_circle_tan_total++;      /* 全程累计：第 1/2 次进圈，第 3 次出圈 */
    }
    return rise;
}

/* 圆状态机，每拍推进一次；只在 LINE_FOLLOW 时调用 */
static void Task_Circle_Tick(float dt, int tangent_edge) {
    if (!s_circle_enabled) {
        return;
    }

    switch (s_circle_state) {

    case CIRCLE_ARMED:
        /* 第一次"分开"就等于已经离开直线、拐到圆弧上了：
         * 立刻切软权重表 + 压住直角转弯判断，否则圆弧会把车往右拽，
         * 拽到 S1 也压黑就变成 S0+S1+S2，直接被当成直角弯。 */
        if (s_circle_splits > 0U) {
            s_circle_arm_ms += dt * 1000.0f;
            if (s_circle_arm_ms >= s_circle_cfg.enter_timeout_ms) {
                s_circle_splits = 0U;       /* 假分开：这么久没等到第 2 次分开，恢复正常 */
                s_circle_arm_ms = 0.0f;
                break;
            }
        }

        /* 直线 -> 过渡弧 -> 圆，要连续数到 enter_splits 次"分开"才真正上圆 */
        if (tangent_edge) {
            if (s_circle_splits == 0U) {
                s_circle_arm_ms = 0.0f;
            }
            if (s_circle_splits < 255U) { s_circle_splits++; }
            if (s_circle_splits >= s_circle_cfg.enter_splits) {
                s_circle_splits = 0U;
                s_circle_arm_ms = 0.0f;
                s_circle_ms = 0.0f;
                s_circle_tan_base = s_circle_tan_total;   /* 记下进圈时的切线数 */
                if (s_circle_cfg.debug_stop_ms != 0U) {
                    s_circle_state = CIRCLE_HOLD;
                } else {
                    s_circle_state = CIRCLE_RUN;
                }
                Tracking_PID_Reset();
            }
        }
        break;

    case CIRCLE_HOLD:
        s_circle_ms += dt * 1000.0f;
        if (s_circle_ms >= s_circle_cfg.debug_stop_ms) {
            s_circle_state = CIRCLE_RUN;
            s_circle_ms = 0.0f;
            Tracking_PID_Reset();
        }
        break;

    case CIRCLE_RUN:
        s_circle_ms += dt * 1000.0f;
        /* 出圈判据：进圈之后再数 N 个切线就算出口（默认 1，加上进圈的 2 次相当于全程第 3 次）。
         * 原来直接比"全程第 3 次"，绕圆时 S1 常常一直黑，图案不再产生上升沿，
         * 第 3 个边沿压根不来 → 一直留在圆里。按"进圈后的增量"数就稳了。 */
        if (s_circle_ms >= s_circle_cfg.min_loop_ms &&
            (uint8_t)(s_circle_tan_total - s_circle_tan_base) >= s_circle_cfg.exit_total_n) {
            s_circle_state = CIRCLE_DONE;
            Tracking_PID_Reset();
            BSP_Gray_TurnCountClear();
        } else if (s_circle_ms >= s_circle_cfg.max_loop_ms) {
            s_circle_state = CIRCLE_DONE;
            Tracking_PID_Reset();
        }
        break;

    case CIRCLE_DONE:
    default:
        break;
    }
}

static int Task_Circle_SuppressTurn(void) {
    if (s_circle_state == CIRCLE_HOLD || s_circle_state == CIRCLE_RUN) {
        return 1;
    }
    if (s_circle_state == CIRCLE_ARMED && s_circle_splits > 0U) {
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
 * 选路（ROUTE_SELECT）和沿路（ROUTE_RUN）阶段一律关闭：
 * 那两段的转向由阶段机自己发起，带红蓝镜像；
 * 通用判据只看原始灰度图案、不镜像，会在 ALL 凑齐之前抢先起转
 * （横向线先出现"四路黑"→ 被判成 TurnLeft/Right），导致蓝方也左转。
 * 只在 FINISH（隧道段）开放。 */
static int Task_TurnLogicEnabled(void) {
    if (s_mission_enabled) {
        return (s_phase == TASK_PHASE_FINISH);
    }
    return !Task_Circle_SuppressTurn();
}

/* 转弯前保持直行的拍数（10ms/拍），V2.2 原值 45。
 * 60 拍 ≈ 600ms，0.17m/s 下先直行约 10.2cm 再转；
 * 若出现"转多了 / 冲过路口"，把这个值降到 15~20 试。 */
#define TASK_TURN_DELAY_N   60

static void Task_StartTurnEx(int left, float wz, float time_s) {
    float margin = s_turn_to_def - s_turn_time_def;   /* 默认余量，通常 0.5s */

    s_turn_wz   = (wz > 0.0f)     ? wz     : s_turn_wz_def;
    s_turn_time = (time_s > 0.0f) ? time_s : s_turn_time_def;

    s_turn_timeout = s_turn_time + margin;
    if (s_turn_timeout <= s_turn_time) {
        s_turn_timeout = s_turn_time + 0.5f;          /* 配置里余量给了 <=0，兜个底 */
    }

    s_turn_confirm = 0U;
    s_turn_arm = 0U;
    s_turn_delay_time = TASK_TURN_DELAY_N;
    s_turn_timer = 0.0f;
    s_after_circle = 0U;      /* 出圈后已经走到下一个直角弯：After 表可以退场了 */
    Tracking_PID_Reset();
    s_state = left ? TASK_TURN_LEFT : TASK_TURN_RIGHT;
}

static void Task_StartTurn(int left) {
    Task_StartTurnEx(left, 0.0f, 0.0f);
}

/* 阶段机推进一拍：只在 LINE_FOLLOW 时调用 */
static void Task_Phase_Tick(float dt, TaskGrayState_t gray) {
    TaskGrayState_t mgray;

    if (!s_mission_enabled) {
        return;
    }

    if (s_phase_ms < 60000U) {
        s_phase_ms = (uint16_t)(s_phase_ms + (uint16_t)(dt * 1000.0f));
    }

    mgray = Task_MirrorGray(gray);   /* 蓝方把左右图案对调 */

    switch (s_phase) {

    case TASK_PHASE_ROUTE_SELECT:
        if (gray != TaskGray_All) {
            s_route_ready = 1U;
        }
        if (s_route_ready && gray == TaskGray_All) {
            if (s_phase_cnt < 65535U) { s_phase_cnt++; }
        } else {
            s_phase_cnt = 0U;
        }
        if (s_phase_cnt >= s_mission_cfg.confirm_n) {
            s_phase_cnt = 0U;
            s_phase_ms = 0U;
            if (s_mission_cfg.route == 1U) {
                Task_StartTurn(Task_MirrorLeft(1));
            } else if (s_mission_cfg.route == 3U) {
                Task_StartTurn(Task_MirrorLeft(0));
            }
            s_phase = TASK_PHASE_ROUTE_RUN;
        }
        break;

    case TASK_PHASE_ROUTE_RUN:
        /* 选路完成后先走满 route_run_guard_ms 再允许判交汇点：
         * 刚拐上横线/刚过路口时，分岔线残留和拐角图案很容易被当成汇合点。
         * 计时用 s_phase_ms，它只在循迹状态累加（转弯期间冻结），
         * 所以这 5 秒是从"路口那一转结束"开始算的。 */
        if (s_phase_ms < s_mission_cfg.route_run_guard_ms) {
            s_phase_cnt = 0U;
            break;
        }

        if (s_mission_cfg.route == 1U) {
            /* 横线尽头：看到"中间三路黑"或"线往左拐"就右转一个角度进圆。
             * 这里用物理图案 gray（不再过红蓝镜像），方向也写死为右转，
             * 和现场实测一致；换回红方时如果要镜像，把 gray 换回 mgray。 */
            if (gray == TaskGray_TurnLeft || BSP_Gray_MidThree()) {
                if (s_phase_cnt < 65535U) { s_phase_cnt++; }
            } else {
                s_phase_cnt = 0U;
            }
            if (s_phase_cnt >= s_mission_cfg.confirm_n) {
                s_phase_cnt = 0U;
                Task_StartTurnEx(0, 0.3f, 1.0f);   /* 0 = 右转，1.1 rad/s × 1.1 s ≈ 69° */
                s_phase = TASK_PHASE_CIRCLE;
                s_phase_ms = 0U;
                s_light_armed = 1U;
                Task_CircleReset();
            }
        } else if (s_mission_cfg.route == 3U) {
            if (mgray == TaskGray_TurnLeft) {
                if (s_phase_cnt < 65535U) { s_phase_cnt++; }
            } else {
                s_phase_cnt = 0U;
            }
            if (s_phase_cnt >= s_mission_cfg.confirm_n) {
                s_phase_cnt = 0U;
                Task_StartTurnEx(Task_MirrorLeft(0), 0.3f, 1.0f);
                s_phase = TASK_PHASE_CIRCLE;
                s_phase_ms = 0U;
                s_light_armed = 1U;
                Task_CircleReset();
            }
        } else {
            if (BSP_Gray_TurnCountGet() >= 8) {
                s_phase = TASK_PHASE_MIDTHREE;
                s_phase_ms = 0U;
                s_turn_confirm = 0U;
                s_turn_arm = 0U;
                s_arm_count = 0U;
            }
        }
        break;

    case TASK_PHASE_MIDTHREE:
        if (BSP_Gray_MidThree()) {
            if (s_phase_cnt < 65535U) { s_phase_cnt++; }
        } else {
            s_phase_cnt = 0U;
        }
        if (s_phase_cnt >= s_mission_cfg.confirm_n) {
            s_phase_cnt = 0U;
            Task_StartTurnEx(Task_MirrorLeft(1), 0.45f, 1.1f);
            s_phase = TASK_PHASE_CIRCLE;
            s_phase_ms = 0U;
            s_light_armed = 1U;
            Task_CircleReset();
        }
        break;

    case TASK_PHASE_CIRCLE:
        if (s_circle_state == CIRCLE_DONE) {
            s_phase = TASK_PHASE_FINISH;
            s_phase_ms = 0U;
            /* 刚出圈：出口那个拐角图案会被 FINISH 的通用直角判据抢转，
             * 先封锁一段时间再放开。 */
            s_after_circle = 1U;   /* 出圈后先按 After 表跟，别被切点往右带 */
            /* 记下出圈时的转弯计数，FINISH 里等它涨一次（= 又转完一个弯）再提速 */
            s_boost_base = (uint16_t)BSP_Gray_TurnCountGet();
            s_boost_done = 0U;
            s_turn_confirm = 0U;
            s_turn_arm = 0U;
            s_arm_count = 0U;
        }
        break;

    case TASK_PHASE_FINISH:
        /* 出圈后先完成一个直角弯，再把前进速度换成巡航速度 finish_vx */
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

/* 转弯一拍：原地自转并计时，到时回到循迹；超时则安全停车 */
static BodyVel_t Task_TurnTick(float dt, float wz) {
    BodyVel_t out = { 0.0f, 0.0f, wz };
    s_turn_timer += dt;
    if (s_turn_timer > s_turn_timeout) {
        s_state = TASK_STOP;
    } else if (s_turn_timer > s_turn_time) {
        Task_ExitTurn();
    }
    return out;
}

/* 转弯结束后清循迹积分，防止旧积分让vy突跳 */
static void Task_ExitTurn(void) {
    s_state = TASK_LINE_FOLLOW;
    s_turn_confirm = 0U;
    s_turn_arm = 0U;
    s_arm_count = 0U;
    Tracking_PID_Reset();
    BSP_Gray_TurnCountAdd();
}

BodyVel_t Task_Update(float dt, TaskGrayState_t gray, float gray_weight,
                      GrayCirclePattern_t circle_pattern) {
    BodyVel_t out = { 0.0f, 0.0f, 0.0f };
    int tangent_edge;

    if (s_hold != 0U) {
        return out;      /* 原地保持：状态机冻结，输出零速度 */
    }

    /* 边沿检测每拍都做（转弯期间也做），目的是让 prev 始终跟得上实际图案，
     * 这样转弯结束后不会凭空产生假边沿。
     * 但"计数"只在循迹时做 —— 原地旋转期间扫到的图案不算前进碰到分开点。 */
    tangent_edge = Circle_TangentEdge(circle_pattern);

    if (s_state == TASK_LINE_FOLLOW) {
        if (Task_CirclePhaseActive()) {
            Task_Circle_Tick(dt, tangent_edge);
        }
        Task_Phase_Tick(dt, gray);      /* 可能启动一次转弯，或切到下一阶段 */
    }

    switch (s_state) {

    case TASK_LINE_FOLLOW:
        /* 调试：识别到切点后原地停车，out 保持 {0,0,0} */
        if (s_circle_state == CIRCLE_HOLD) {
            break;
        }

        out.vx = s_line_vx;
        out.wz = Tracking_PID_Calc(0, gray_weight, dt)*6.3f;

        /* 选路/沿路/圆阶段由阶段机自己管转向，通用直角判断关闭 */
        if (!Task_TurnLogicEnabled()) {
            s_turn_confirm = 0U;
            s_turn_arm = 0U;    /* 回到通用判断时重新走"看到直线才武装"的流程 */
            s_arm_count = 0U;
            break;
        }

        if (s_turn_arm == 0U) {
            if (gray == TaskGray_Straight) {
                if (s_arm_count < 10U) {
                    s_arm_count++;
                }
                if (s_arm_count >= 10U) {
                    s_turn_arm = 1U;
                    s_arm_count = 0U;
                }
            } else {
                s_arm_count = 0U;
            }
        }

        if (s_turn_arm != 0U && (gray == TaskGray_TurnLeft || gray == TaskGray_TurnRight)) {
            if (s_turn_confirm < 10U) {
                s_turn_confirm++;
            }
        } else {
            s_turn_confirm = 0U;
        }

        if (s_turn_arm != 0U && s_turn_confirm >= 4U) {
            /* 线往哪边拐就往哪边转，这是车身坐标，不做红蓝镜像 */
            Task_StartTurn(gray == TaskGray_TurnLeft);
        }
        break;

    case TASK_TURN_LEFT:
        if (s_turn_delay_time > 0) {
            if (!s_boost_done) out.vx = s_line_vx;
            else out.vx = 0.08f;
            s_turn_delay_time -= 1;
            break;
        }
        out = Task_TurnTick(dt, s_turn_wz);

        break;

    case TASK_TURN_RIGHT:
        if (s_turn_delay_time > 0) {
            if (!s_boost_done) out.vx = s_line_vx;
            else out.vx = 0.08f;
            s_turn_delay_time -= 1;
            break;
        }
        out = Task_TurnTick(dt, -s_turn_wz);
        break;

    case TASK_STOP:
    default:
        break;   /* 全零锁定，复位后退出 */
    }

    return out;
}

TaskState_t Task_GetState(void) {
    return s_state;
}

GrayWeightMode_t Task_GetWeightMode(void) {
    /* 刚出圈、还没走到下一个直角弯：用出圈专用表，
     * 否则切点图案会把车往右带一点，下一个直角弯就被错过了。 */
    if (s_after_circle != 0U) {
        return Gray_WeightMode_After;
    }
    if (!s_circle_enabled || !Task_CirclePhaseActive()) {
        return Gray_WeightMode_Straight;
    }
    if (s_circle_state == CIRCLE_HOLD) {
        return Gray_WeightMode_Circle;
    }
    if (s_circle_state == CIRCLE_RUN) {
        /* 已经数到出口那一次切线：切回软表，出圈这段别猛拉 */
        if ((uint8_t)(s_circle_tan_total - s_circle_tan_base) >= s_circle_cfg.exit_total_n) {
            return Gray_WeightMode_CircleLS;
        }
        return Gray_WeightMode_Circle;
    }
    /* 过了第一次"分开"、还在过渡弧上：用软表，别猛拉 */
    if (s_circle_state == CIRCLE_ARMED && s_circle_splits > 0U) {
        return Gray_WeightMode_CircleLS;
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
