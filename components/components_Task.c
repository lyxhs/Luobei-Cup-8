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
/* 直行延时期间的方向保险（只对通用直角弯打开）：
 * 起转前要直行 60 拍越过路口，这段时间若连续看到"反方向"的直角图案，
 * 就把本次转弯方向翻过来。全白视为没有信息，不计数也不清零。 */
static uint8_t s_turn_flip_enable = 0U;
static uint8_t s_delay_flip_cnt = 0U;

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
/* 红方第 3 条切线（出圈第一条）的兜底计数：车身加大后出圈对不准切点，
 * 切点会表现为"右侧三路全黑"，单独数连续拍数。 */
static uint8_t  s_red_tan3_cnt = 0U;
static uint16_t s_tan3_pause_ms = 0U; /* 调试：第 3 条切线后原地暂停剩余 ms */
/* 切点释放去抖：连续"非切点"拍数。初值给满，允许复位后第一次切线。 */
static uint8_t  s_tan_low_cnt = 255U;
/* 连续"非切点"的毫秒数：图案真正离开切点多久。
 * 判断"第 1 条和第 2 条至少隔 500ms"要用它，而不是只用"距上一次边沿的时间"——
 * 同一条切线图案停留超过 500ms、中间抖一下就会骗过边沿间隔。 */
static float    s_tan_low_ms = 10000.0f;
static uint8_t  s_after_circle = 0U;    /* 1 = 刚出圈、还没到下一个直角弯：用 After 权重表 */
static uint8_t  s_big_err_cnt = 0U;     /* 大偏移持续拍数：够 TASK_BIG_ERR_N 就降速 */
static uint8_t  s_all_turn_cnt = 0U;    /* FINISH 里"5 路全黑"连续拍数（出圈后直角弯用） */
static float    s_tan_gap_ms = 60000.0f;/* 距上一次"有效切线"的时间 ms（初值 = 允许第一次） */
static uint16_t s_post_circle_ms = 0U;  /* 出圈后的封锁剩余时间：期间禁止通用直角判据 */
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
    s_red_tan3_cnt = 0U;
    s_tan3_pause_ms = 0U;
    s_tan_low_cnt = 255U;            /* 复位后第一次切线允许立即产生 */
    s_tan_low_ms = 60000.0f;
    s_tan_gap_ms = 60000.0f;         /* 复位后第一次切线不受间隔限制 */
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
    s_turn_flip_enable = 0U;
    s_delay_flip_cnt = 0U;

    Task_CircleReset();
    s_phase = TASK_PHASE_ROUTE_SELECT;
    s_phase_cnt = 0U;
    s_phase_ms = 0U;
    s_route_ready = 0U;
    s_light_armed = 0U;
    s_boost_done = 0U;
    s_boost_base = 0U;
    s_hold = 0U;
    s_big_err_cnt = 0U;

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

/* 红方第 3 条切线（出圈第一条）的兜底判据。
 * 车身加大后，绕完一圈出场时车头容易对不准切点：红方正常切点是
 * "最左 + 中间/右侧"，实测会表现为"右侧三路（S1/S2/S3）全黑"。
 * 只对红方、只在圆上、且只在第 3 条（tan_total==2）生效，连续 2 拍才算，
 * 避免把普通直道/拐角图案误当切线。 */
#define TASK_RED_TAN3_N      2U

static int Circle_RedThirdTan(void) {
    if (s_route_side != 0U) {                 /* 只红方（0=红，1=蓝） */
        s_red_tan3_cnt = 0U;
        return 0;
    }
    if (s_circle_state != CIRCLE_RUN) {       /* 必须已经在圆上 */
        s_red_tan3_cnt = 0U;
        return 0;
    }
    if (s_circle_tan_total != 2U) {           /* 只认第 3 条（前两条 = 进圈） */
        s_red_tan3_cnt = 0U;
        return 0;
    }
    /* 关键：刚进圈时，进圈那条直线会从车的右侧扫过去，同样会出现
     * {S1,S2,S3} 全黑。如果这里不设时间门槛，就会把"进圈直道的尾巴"
     * 误记成第 3 条切线，真正的第 3 条变成第 4 条 → 圈还没绕完就判出圈，
     * FINISH 的直角判据立刻在出口把车转走（红方是左转 90°）。
     * 用 min_loop_ms 作为"至少绕了这么久"的下限，和出圈判据保持一致。 */
    if (s_circle_ms < (float)s_circle_cfg.min_loop_ms) {
        s_red_tan3_cnt = 0U;
        return 0;
    }

    /* 第 3 条切点的图案：右侧三路全黑，或五路全黑（ALL）。
     * ALL 本身包含 S1/S2/S3，这里显式列出，便于现场对照读数。 */
    {
        int right_three = (Gray_Check[0] && Gray_Check[1] && Gray_Check[2]);
        int all_black = (Gray_Check[0] && Gray_Check[1] && Gray_Check[2] &&
                         Gray_Check[3] && Gray_Check[4]);
        if (right_three || all_black) {
            if (s_red_tan3_cnt < TASK_RED_TAN3_N) {
                s_red_tan3_cnt++;
            }
        } else {
            s_red_tan3_cnt = 0U;
        }
    }

    return (s_red_tan3_cnt >= TASK_RED_TAN3_N) ? 1 : 0;
}

/* 切点释放去抖：图案要连续这么多拍都不是切点，才允许下一次上升沿。
 * 车身加大后探头会在切点上停留/抖一下，1 拍低电平不能算"离开切点"。
 * 3 拍 ≈ 30~45ms。 */
#define TASK_TAN_RELEASE_N   3U

/* 切点上升沿检测。每拍都要调（包括原地转弯期间），
 * 这样转弯结束后的第一拍不会凭空产生一个假边沿。 */
static int Circle_TangentEdge(GrayCirclePattern_t pat, float dt) {
    if (!s_circle_enabled) {
        return 0;
    }
    int tan = (pat == Gray_Circle_Tangent) ? 1 : 0;
    /* 每拍都调，保证"连续 2 拍"的计数在图案消失时会被清零 */
    if (Circle_RedThirdTan() != 0) {
        tan = 1;                              /* 红方第 3 条切线的兜底 */
    }

    float low_before = s_tan_low_ms;   /* 本拍上升沿之前，图案已经离开切点多久 */
    int rise = 0;
    if (tan) {
        /* 上升沿必须满足：上一拍不是切点，且此前已连续 TASK_TAN_RELEASE_N 拍不是切点。
         * 少了这道，同一条切线抖一下就会再算一次（转弯期间 splits 还没更新，
         * 原来的 500ms 成对间隔规则此时是关的）。 */
        if (!s_circle_prev_tan && s_tan_low_cnt >= TASK_TAN_RELEASE_N) {
            rise = 1;
        }
        s_tan_low_cnt = 0U;
        s_tan_low_ms = 0.0f;
    } else {
        if (s_tan_low_cnt < 255U) {
            s_tan_low_cnt++;
        }
        if (s_tan_low_ms < 60000.0f) {
            s_tan_low_ms += dt * 1000.0f;
        }
    }
    s_circle_prev_tan = tan;

    if (rise) {
        /* 原地转弯期间扫到的图案不计：车没前进，是在同一位置来回扫。
         * 只更新上面的 prev/去抖状态，不产生边沿。 */
        if (s_state != TASK_LINE_FOLLOW) {
            rise = 0;
        }
    }

    if (rise) {
        /* 最小间隔成对生效：第 1↔2 次（进圈）、第 3↔4 次（出圈）之间都要 >= tan_min_gap_ms。
         * 但"第 2 次（进圈结束）→ 第 3 次（出圈起点）"不限制：
         * 每对里第 1 个边沿直接认，第 2 个才检查间隔。 */
        uint8_t exit_cnt = (uint8_t)(s_circle_tan_total - s_circle_tan_base);
        int need_gap = 0;

        if (s_circle_tan_total == 1U) {
            /* 进圈的第 2 条切线：与第 1 条至少隔 tan_min_gap_ms。
             * 用 total 而不是 splits 来判断——第 1 条如果是在进圈转弯期间扫到的，
             * splits 还没更新，原来的条件会让 500ms 间隔完全失效。 */
            need_gap = 1;
        } else if (s_circle_state == CIRCLE_RUN && exit_cnt >= 1U) {
            need_gap = 1;                   /* 出圈的第 2 次 */
        }

        if (need_gap &&
            (s_tan_gap_ms < (float)s_circle_cfg.tan_min_gap_ms ||
             low_before < (float)s_circle_cfg.tan_min_gap_ms)) {
            rise = 0;                       /* 同一对里两次切线挨太近，这次作废 */
        }

        if (rise) {
            s_tan_gap_ms = 0.0f;            /* 有效边沿，重新计时 */
            if (s_circle_tan_total < 255U) {
                s_circle_tan_total++;
            }
            /* 调试：第 3 条切线成立时原地暂停一小段时间，方便现场确认识别点。 */
            if (s_circle_state == CIRCLE_RUN && s_circle_tan_total == 3U &&
                s_circle_cfg.tan3_stop_ms != 0U) {
                s_tan3_pause_ms = s_circle_cfg.tan3_stop_ms;
            }
        }
    }

    if (s_tan_gap_ms < 60000.0f) {
        s_tan_gap_ms += dt * 1000.0f;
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
        /* 3 号路：过交汇点（进圆转弯结束）后 s_phase_ms 从 0 起算，
         * 若 1s（CFG_ROUTE3_FIRST_TAN_MS）内一个切点都没检测到，
         * 自动认为第 1 个切点已检测到：等价于一次有效切线边沿，
         * 把 splits / tan_total 各加 1，让下一个真实切点作为第 2 个凑满进圈。
         * 用 tan_total == 0 保证整个进圈过程只补一次（超时清 splits 后也不会再补）。 */
        if (s_mission_cfg.route == 3U &&
            s_mission_cfg.route3_first_tan_ms != 0U &&
            s_phase == TASK_PHASE_CIRCLE &&
            s_circle_splits == 0U &&
            s_circle_tan_total == 0U &&
            s_phase_ms >= s_mission_cfg.route3_first_tan_ms) {
            s_circle_splits = 1U;
            s_circle_tan_total = 1U;
            s_circle_arm_ms = 0.0f;
            break;
        }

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
        /* 出圈判据：进圈后再数满 exit_total_n 个切线就算出口。
         * 由进圈后增量计数（tan_total - tan_base）判断，不直接比全程第几个。 */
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
 * 1/3 号路：选路（ROUTE_SELECT）和沿路（ROUTE_RUN）一律关闭，转向由阶段机自己发起、带红蓝镜像。
 * 2 号路：ROUTE_RUN 里要判通道的 8 个直角弯，所以开放；但刚过选路 ALL 时先封锁
 *         route_all_guard_ms，否则横线出口的单侧三黑会被当成直角弯。
 * FINISH（隧道段）：开放。 */
static int Task_TurnLogicEnabled(void) {
    if (s_mission_enabled) {
        /* 刚出圈的一小段时间内不判直角弯：
         * CIRCLE_DONE 同拍就把阶段切到 FINISH，出口的切线/拐角图案会被立刻当成 90° 转掉。 */
        if (s_post_circle_ms > 0U) {
            return 0;
        }
        if (s_phase == TASK_PHASE_FINISH) {
            return 1;
        }
        /* 2 号路：中间通道里允许直角转弯。
         * ROUTE_RUN 分支靠 BSP_Gray_TurnCountGet() >= 8 才能进 MIDTHREE，
         * 而转弯计数只在 Task_ExitTurn() 里累加 —— 这里不开，计数永远是 0，2 号路就卡死在 ROUTE_RUN。 */
        if (s_mission_cfg.route == 2U && s_phase == TASK_PHASE_ROUTE_RUN) {
            /* 刚过选路 ALL：横线出口会先后出现单侧三黑（S3/S4/S5 或 S1/S2/S3），
             * 正好命中 TurnLeft/TurnRight 模板，4 拍确认就会误起转。
             * 先封锁 route_all_guard_ms，等整排探头完全离开横线再开通用判据。
             * s_phase_ms 在切到 ROUTE_RUN 时清零，只在循迹状态累加。 */
            if (s_phase_ms < s_mission_cfg.route_all_guard_ms) {
                return 0;
            }
            return 1;
        }
        /* 1/3 号路：交汇点之前（ROUTE_SELECT / ROUTE_RUN）不判直角，交给阶段机自己转 */
        return 0;
    }
    return !Task_Circle_SuppressTurn();
}

/* 灰度偏移 → 角速度的最后一级增益：
 *   wz = Tracking_PID_Calc(0, weight, dt) × TASK_TRACK_GAIN
 * 6.3 偏猛：偏出一格内侧轮就反转（变成原地转）；2.2 实测带不动循迹；取 5.8。 */
#define TASK_TRACK_GAIN     5.8f

/* 大偏移降速：|weight| 超过阈值时把前进速度降到 line_vx × 比例。
 * 物理依据：内侧轮速度 = vx − k·ω，偏移大时 k·ω 会吃掉 vx；
 * 降速让车走一条"更紧但走得出来"的弧，而不是原地搓。
 * 用"连续 N 拍"判定 + 逐拍衰减做滞回，避免在阈值附近来回切。 */
#define TASK_BIG_ERR_W         3.0f   /* |weight| 超过这个算大偏移（最外侧探头压线） */
#define TASK_BIG_ERR_N         2U     /* 连续几拍才进入降速 */
#define TASK_BIG_ERR_VX_RATIO  0.5f   /* 降速到 line_vx × 这个比例 */

/* 转弯前保持直行的拍数（10ms/拍），V2.2 原值 45。
 * 默认 55 拍 ≈ 550ms，0.17m/s 下先直行约 9.35cm 再转；所有转弯都用这个。
 * 只有 3 号路"进圆之前那个交汇点"的转向单独用 75 拍（≈750ms / 12.75cm）。 */
#define TASK_TURN_DELAY_N          55
#define TASK_TURN_DELAY_N_ROUTE3   75

/* 直角弯确认拍数：图案要连续这么多拍都是同一种 TurnLeft/TurnRight 才起转。
 * 这个数越大越保守：太小会被单拍毛刺误触发，太大又会"漏弯"——
 * 因为真实图案经过拐角时中间常插几拍 Straight/All，一次不是 L/R 就清零重来。
 * 它和"不漏弯"是同一个旋钮的两端，调之前先确认传感器读数本身是干净的。 */
#define TASK_TURN_CONFIRM_N        5U

/* 直行延时里的方向保险：连续多少拍看到"反方向"图案才翻方向。
 * 3 拍 ≈ 30~45ms，只纠正明显反了的情况，避免被单拍毛刺带跑。 */
#define TASK_DELAY_FLIP_N          3U

static void Task_StartTurnEx(int left, float wz, float time_s, int delay_n) {
    float margin = s_turn_to_def - s_turn_time_def;   /* 默认余量，通常 0.5s */

    s_turn_wz   = (wz > 0.0f)     ? wz     : s_turn_wz_def;
    s_turn_time = (time_s > 0.0f) ? time_s : s_turn_time_def;

    s_turn_timeout = s_turn_time + margin;
    if (s_turn_timeout <= s_turn_time) {
        s_turn_timeout = s_turn_time + 0.5f;          /* 配置里余量给了 <=0，兜个底 */
    }

    s_turn_confirm = 0U;
    s_turn_arm = 0U;
    s_all_turn_cnt = 0U;
    s_turn_flip_enable = 0U;      /* 默认不做延时纠偏；Task_StartTurn 会单独打开 */
    s_delay_flip_cnt = 0U;
    /* delay_n > 0 时用调用方给的值，否则用默认 60 拍 */
    s_turn_delay_time = (delay_n > 0) ? delay_n : TASK_TURN_DELAY_N;
    s_turn_timer = 0.0f;
    s_after_circle = 0U;      /* 出圈后已经走到下一个直角弯：After 表可以退场了 */
    Tracking_PID_Reset();
    s_state = left ? TASK_TURN_LEFT : TASK_TURN_RIGHT;
}

static void Task_StartTurn(int left) {
    Task_StartTurnEx(left, 0.0f, 0.0f, 0);
    /* 通用直角弯才允许"直行延时里看到反方向就翻方向"。
     * 阶段机自己发起的转弯（1/3 号路、MIDTHREE）走 Task_StartTurnEx，不受影响。 */
    s_turn_flip_enable = 1U;
}

/* 直行延时期间的方向保险。
 * 起转前先直行 TASK_TURN_DELAY_N 拍越过路口，这段时间里如果连续
 * TASK_DELAY_FLIP_N 拍看到"反方向"的直角图案，就把本次转弯方向翻过来；
 * 剩余延时继续走，真正起转时按新方向转。
 * 全白（五路都不压黑）视为没有信息：不计数、也不清零。
 * 其它图案（Straight / ALL / Lost）会打断"连续"，计数清零。 */
static void Task_DelayFlipCheck(TaskGrayState_t gray) {
    TaskGrayState_t other;

    if (s_turn_flip_enable == 0U) {
        return;
    }

    if (Gray_Check[0] == 0 && Gray_Check[1] == 0 && Gray_Check[2] == 0 &&
        Gray_Check[3] == 0 && Gray_Check[4] == 0) {
        return;                     /* 全白：没有方向信息，保持计数不动 */
    }

    other = (s_state == TASK_TURN_LEFT) ? TaskGray_TurnRight : TaskGray_TurnLeft;
    if (gray == other) {
        if (s_delay_flip_cnt < TASK_DELAY_FLIP_N) {
            s_delay_flip_cnt++;
        }
    } else {
        s_delay_flip_cnt = 0U;
    }

    if (s_delay_flip_cnt >= TASK_DELAY_FLIP_N) {
        s_delay_flip_cnt = 0U;
        s_state = (s_state == TASK_TURN_LEFT) ? TASK_TURN_RIGHT : TASK_TURN_LEFT;
    }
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

    /* 出圈后直角判据封锁倒计时 */
    if (s_post_circle_ms > 0U) {
        uint16_t step = (uint16_t)(dt * 1000.0f);
        s_post_circle_ms = (s_post_circle_ms > step) ? (uint16_t)(s_post_circle_ms - step) : 0U;
    }

    mgray = Task_MirrorGray(gray);   /* 蓝方把左右图案对调 */

    switch (s_phase) {

    case TASK_PHASE_ROUTE_SELECT:
        /* 车正式开始移动后的一小段时间内不检测选路 ALL：
         * s_phase_ms 只在 Task_Update 未 hold 时累加，hold 期间冻结，
         * 所以它从脱离 hold、车开始走的那一刻从 0 起算。
         * 封锁期内清零 ready/cnt，封锁结束后要重新看到非 ALL 再数 ALL。 */
        if (s_phase_ms < s_mission_cfg.route_start_guard_ms) {
            s_route_ready = 0U;
            s_phase_cnt = 0U;
            break;
        }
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
            /* 选路方向由路线号唯一确定，不能走 Task_StartTurn：
             * 那个版本会打开"直行延时里连续看到反方向就翻方向"的保险，
             * 车压过选路 ALL 横线时，两侧探头先后离开横线，稍微一偏就会出现
             * 3 拍反方向图案，把 3 号路的右转翻成左转（跑到 1 号路）。
             * 阶段机自己发起的转弯一律用 Task_StartTurnEx（不做纠偏）。 */
            if (s_mission_cfg.route == 1U) {
                Task_StartTurnEx(Task_MirrorLeft(1), 0.0f, 0.0f, 0);
            } else if (s_mission_cfg.route == 3U) {
                Task_StartTurnEx(Task_MirrorLeft(0), 0.0f, 0.0f, 0);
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
            /* 横线尽头进圆：判据用镜像后的 mgray，转向用 Task_MirrorLeft。
             * 蓝方（s_route_side=1）：检测到物理"左拐"→ 右转；
             * 红方（s_route_side=0）：检测到物理"右拐"→ 左转。 */
            if (mgray == TaskGray_TurnLeft || BSP_Gray_MidThree()) {
                if (s_phase_cnt < 65535U) { s_phase_cnt++; }
            } else {
                s_phase_cnt = 0U;
            }
            if (s_phase_cnt >= s_mission_cfg.confirm_n) {
                s_phase_cnt = 0U;
                Task_StartTurnEx(Task_MirrorLeft(1), 0.45f, 1.0f, 0);   /* 蓝右 / 红左 */
                s_phase = TASK_PHASE_CIRCLE;
                s_phase_ms = 0U;
                Task_CircleReset();
            }
        } else if (s_mission_cfg.route == 3U) {
            if (mgray == TaskGray_All||mgray == TaskGray_TurnRight) {
                if (s_phase_cnt < 65535U) { s_phase_cnt++; }
            } else {
                s_phase_cnt = 0U;
            }
            if (s_phase_cnt >= s_mission_cfg.confirm_n) {
                s_phase_cnt = 0U;
                /* 3 号路"进圆之前的交汇点"这一次转向用 75 拍延时。
                 * 蓝方左转；红方检测到物理"右拐"→ 右转。 */
                Task_StartTurnEx(Task_MirrorLeft(0), 1.35f, 1.1f, TASK_TURN_DELAY_N_ROUTE3);
                s_phase = TASK_PHASE_CIRCLE;
                s_phase_ms = 0U;
                Task_CircleReset();
            }
        } else {
            /* 2 号路：通道里有 8 个直角弯，全部在 ROUTE_RUN 里转完；
             * 转满 8 个（转角计数 8）再切 MIDTHREE 等中间三路黑进圆。
             * 注意不能设 7：第 7 个弯转完就切阶段，MIDTHREE 里直角判据是关的，
             * 第 8 个弯就会被直接冲过去。 */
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
            /* 交汇点之后这一转：蓝方左转、红方右转（镜像）
             * 0.45 rad/s × 1.1 s ≈ 28° */
            Task_StartTurnEx(Task_MirrorLeft(0), 0.5f, 1.1f, 0);
            s_phase = TASK_PHASE_CIRCLE;
            s_phase_ms = 0U;
            Task_CircleReset();
        }
        break;

    case TASK_PHASE_CIRCLE:
        if (s_circle_state == CIRCLE_DONE) {
            s_phase = TASK_PHASE_FINISH;
            s_phase_ms = 0U;
            s_light_armed = 1U;    /* 出圆之后才开始检测红绿灯 */
            /* 刚出圈：出口那个拐角图案会被 FINISH 的通用直角判据抢转，
             * 先封锁一段时间再放开。 */
            s_after_circle = 1U;   /* 出圈后先按 After 表跟，别被切点往右带 */
            s_post_circle_ms = s_circle_cfg.exit_guard_ms;   /* 出圈后短暂禁止直角判据 */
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
    if (s_tan3_pause_ms > 0U) {
        uint16_t step = (uint16_t)(dt * 1000.0f);
        s_tan3_pause_ms = (s_tan3_pause_ms > step)
                        ? (uint16_t)(s_tan3_pause_ms - step) : 0U;
        return out;      /* 第 3 条切线调试暂停：冻结状态机并输出零速度 */
    }

    /* 边沿检测每拍都做（转弯期间也做），目的是让 prev 始终跟得上实际图案，
     * 这样转弯结束后不会凭空产生假边沿。
     * 但"计数"只在循迹时做 —— 原地旋转期间扫到的图案不算前进碰到分开点。 */
    tangent_edge = Circle_TangentEdge(circle_pattern, dt);

    if (s_state == TASK_LINE_FOLLOW) {
        if (Task_CirclePhaseActive()) {
            Task_Circle_Tick(dt, tangent_edge);
        }
        Task_Phase_Tick(dt, gray);      /* 可能启动一次转弯，或切到下一阶段 */
    }

    switch (s_state) {

    case TASK_LINE_FOLLOW:
        /* 调试：识别到切点后原地停车，out 保持 {0,0,0} */
        if (s_circle_state == CIRCLE_HOLD || s_tan3_pause_ms > 0U) {
            break;
        }

        out.vx = s_line_vx;
        out.wz = Tracking_PID_Calc(0, gray_weight, dt) * TASK_TRACK_GAIN;

        /* 大偏移降速：偏移大到最外侧探头压线时，前进速度降到一半，
         * 让车走"更紧但走得出来"的弧，而不是内侧轮反转、原地搓。
         * 进入要连续 N 拍，退出时逐拍衰减，避免阈值附近来回切。 */
        {
            float aw = (gray_weight >= 0.0f) ? gray_weight : -gray_weight;

            if (aw > TASK_BIG_ERR_W) {
                if (s_big_err_cnt < 20U) { s_big_err_cnt++; }
            } else if (s_big_err_cnt > 0U) {
                s_big_err_cnt--;
            }

            if (s_big_err_cnt >= TASK_BIG_ERR_N) {
                out.vx = s_line_vx * TASK_BIG_ERR_VX_RATIO;
            }
        }

        /* 选路/沿路/圆阶段由阶段机自己管转向，通用直角判断关闭 */
        if (!Task_TurnLogicEnabled()) {
            s_turn_confirm = 0U;
            s_turn_arm = 0U;    /* 回到通用判断时重新走"看到直线才武装"的流程 */
            s_arm_count = 0U;
            break;
        }

        /* 武装取消：只要当前阶段允许判直角，就视为已武装。
         * 原来的"连续 5 拍中间压黑直线"门槛会漏掉出圈后紧跟的横向线，
         * 现在只靠后面"图案连续 TASK_TURN_CONFIRM_N 拍"这一道确认来防误触发。 */
        s_turn_arm = 1U;
        s_arm_count = 0U;

        /* 5 路全黑：只在 FINISH（出圈之后）也当成一个直角弯处理。
         * 出圈后第一个弯常常是横向线，图案是全黑而不是 TurnLeft/Right，
         * 原来这种图案不触发任何转弯。方向固定：蓝方右转、红方左转。
         * 通道阶段（2 号路 ROUTE_RUN）的全黑保持原样，不受影响。 */
        if (s_phase == TASK_PHASE_FINISH && s_turn_arm != 0U && gray == TaskGray_All) {
            if (s_all_turn_cnt < 10U) {
                s_all_turn_cnt++;
            }
        } else {
            s_all_turn_cnt = 0U;
        }

        if (s_phase == TASK_PHASE_FINISH && s_turn_arm != 0U && s_all_turn_cnt >= 3U) {
            s_all_turn_cnt = 0U;
            Task_StartTurn(Task_MirrorLeft(1));   /* 蓝方右转 / 红方左转 */
            break;
        }

        if (s_turn_arm != 0U && (gray == TaskGray_TurnLeft || gray == TaskGray_TurnRight)) {
            if (s_turn_confirm < TASK_TURN_CONFIRM_N) {
                s_turn_confirm++;
            }
        } else {
            s_turn_confirm = 0U;
        }

        if (s_turn_arm != 0U && s_turn_confirm >= TASK_TURN_CONFIRM_N) {
            /* 线往哪边拐就往哪边转，这是车身坐标，不做红蓝镜像 */
            Task_StartTurn(gray == TaskGray_TurnLeft);
        }
        break;

    case TASK_TURN_LEFT:
        if (s_turn_delay_time > 0) {
            Task_DelayFlipCheck(gray);      /* 可能把 s_state 翻成 TASK_TURN_RIGHT */
            if (!s_boost_done) out.vx = s_line_vx;
            else out.vx = 0.08f;
            s_turn_delay_time -= 1;
            break;
        }
        out = Task_TurnTick(dt, s_turn_wz);

        break;

    case TASK_TURN_RIGHT:
        if (s_turn_delay_time > 0) {
            Task_DelayFlipCheck(gray);      /* 可能把 s_state 翻成 TASK_TURN_LEFT */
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
        /* 已经数到第一次出圈切线（全程第 3 次）：切回软表，出圈这段别猛拉。
         * 注意这里用 1，不是 exit_total_n：出圈要数到第 2 次（第 4 次），
         * 中间这 500ms 就是软表区间。 */
        if ((uint8_t)(s_circle_tan_total - s_circle_tan_base) >= 1U) {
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
