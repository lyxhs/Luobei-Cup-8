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

/* ================= 任务阶段机 =================
 *
 *   上电 -> 只循迹直行，什么都不判断（圆/直角全部关闭）
 *        -> ROUTE_SELECT --见到 Gray_All--> 按 route 执行第一条路
 *          route 1: 左转90   route 2: 直行   route 3: 右转90
 *        -> ROUTE_RUN    --见到下一次标记--> 再执行一段
 *          route 1/3: 交点是直角边 -> 按 route 转向（3 号路留给实车改）
 *          route 2  : 末尾中间 3 路压黑 -> 直行
 *        -> CIRCLE       --圆跑完（CIRCLE_DONE）--> FINISH
 *        -> FINISH       通用直角转弯判断接管
 *
 * 互不干扰：CIRCLE 阶段只跑圆状态机、关掉直角判断；
 *           ROUTE_SELECT / ROUTE_RUN 阶段由本机接管转向，也关掉通用直角判断；
 *           FINISH 阶段才把通用直角判断打开。
 *           见到 Gray_All 之前，圆和直角两套判断都不工作，车只沿黑线走。
 */
static TaskMissionCfg_t s_mission_cfg;
static uint8_t  s_mission_enabled = 0U;
static TaskPhase_t s_phase = TASK_PHASE_ROUTE_SELECT;
static uint16_t s_phase_cnt = 0U;   /* 阶段内标记确认计数 */
/* 见到 ALL 之前一律不判断：
 *   上电后必须先看到过"正常线"，才允许把 Gray_All 当成选路区。
 *   否则车身正好压在一块黑区上通电，第一拍就会被判成选路点。 */
static uint8_t  s_route_ready = 0U;

static TaskCircleCfg_t s_circle_cfg;
static uint8_t  s_circle_enabled = 0U;
static TaskCircleState_t s_circle_state = CIRCLE_ARMED;
static int      s_circle_prev_tan = 0;  /* 上一拍是否为分开图案（做上升沿检测） */
static uint8_t  s_circle_splits = 0U;   /* 当前阶段已数到几次"分开" */
static float    s_circle_arm_ms = 0.0f; /* 第 1 次"分开"之后累计的毫秒数（假分开超时用） */
static float    s_circle_ms = 0.0f;     /* 进入 RUN 之后累计的毫秒数 */

static void Task_CircleReset(void) {
    s_circle_state = CIRCLE_ARMED;   /* 不再需要等前置直角弯，上电即武装 */
    s_circle_prev_tan = 0;
    s_circle_splits = 0U;
    s_circle_arm_ms = 0.0f;
    s_circle_ms = 0.0f;
}

/* 注入行为参数（这里的三个转弯值只是默认值，单次转弯可覆盖） */
void Task_Init(float line_vx, float turn_wz, float turn_time_s, float turn_timeout_s) {
    s_line_vx      = line_vx;
    s_turn_wz_def  = turn_wz;
    s_turn_time_def = turn_time_s;
    s_turn_to_def  = turn_timeout_s;
    /* 本次生效值先跟默认值同步 */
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
    s_route_ready = 0U;

    Tracking_PID_Reset();
    BSP_Gray_TurnCountClear();
}

int Task_CircleConfig(const TaskCircleCfg_t *cfg) {
    if (cfg == NULL) {
        /* 初始化阶段的编程错误。嵌入式里没有异常可抛，也不该让车跑飞：
         * 保险起见把圆识别置为关闭，其余循迹/转弯逻辑不受影响，并把错误回报给调用方。 */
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
        /* 路线号非法或确认拍数为 0：阶段机不启动，退回"圆+直角都常开"的老行为 */
        s_mission_enabled = 0U;
        memset(&s_mission_cfg, 0, sizeof(s_mission_cfg));
        s_phase = TASK_PHASE_ROUTE_SELECT;
        s_phase_cnt = 0U;
        s_route_ready = 0U;
        return -1;
    }

    s_mission_cfg = *cfg;
    s_mission_enabled = 1U;
    s_phase = TASK_PHASE_ROUTE_SELECT;
    s_phase_cnt = 0U;
    s_route_ready = 0U;
    return 0;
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
                s_circle_splits = 0U;       /* 重新开始数出圈的分开次数 */
                s_circle_arm_ms = 0.0f;
                s_circle_ms = 0.0f;
                if (s_circle_cfg.debug_stop_ms != 0U) {
                    s_circle_state = CIRCLE_HOLD;   /* 调试：先停车，便于确认识别点 */
                } else {
                    s_circle_state = CIRCLE_RUN;
                }
                Tracking_PID_Reset();       /* 清旧积分，免得拐上圆时 wz 跳变 */
            }
        }
        break;

    case CIRCLE_HOLD:
        /* 原地停车 debug_stop_ms，之后正常进入圈上行驶 */
        s_circle_ms += dt * 1000.0f;
        if (s_circle_ms >= s_circle_cfg.debug_stop_ms) {
            s_circle_state = CIRCLE_RUN;
            s_circle_ms = 0.0f;
            Tracking_PID_Reset();
        }
        break;

    case CIRCLE_RUN:
        s_circle_ms += dt * 1000.0f;
        /* 圆 -> 过渡弧 -> 直线，同样要数 exit_splits 次"分开"才算出圈 */
        if (tangent_edge && s_circle_ms >= s_circle_cfg.min_loop_ms) {
            if (s_circle_splits < 255U) { s_circle_splits++; }
            if (s_circle_splits >= s_circle_cfg.exit_splits) {
                s_circle_state = CIRCLE_DONE;
                Tracking_PID_Reset();
            }
        } else if (s_circle_ms >= s_circle_cfg.max_loop_ms) {
            s_circle_state = CIRCLE_DONE;   /* 兜底：一直没出圈也别一直压着转弯判断 */
            Tracking_PID_Reset();
        }
        break;

    case CIRCLE_DONE:
    default:
        break;                              /* 只转一次，之后再不理会切点图案 */
    }
}

/* 是否已经拐到圆弧/圆上：第一次"分开"就算。
 * 这个区间里禁止直角转弯判断 —— 弧上的 S0+S1+S2 和右直角图案一模一样。 */
static int Task_Circle_SuppressTurn(void) {
    if (s_circle_state == CIRCLE_HOLD || s_circle_state == CIRCLE_RUN) {
        return 1;
    }
    /* 过渡弧：已经过了第一次分开，还没到圆 */
    if (s_circle_state == CIRCLE_ARMED && s_circle_splits > 0U) {
        return 1;
    }
    return 0;
}

/* 圆检测是否允许推进：只在 CIRCLE 阶段（未配置任务时保持老行为，常开） */
static int Task_CirclePhaseActive(void) {
    if (!s_mission_enabled) {
        return 1;
    }
    return (s_phase == TASK_PHASE_CIRCLE);
}

/* 通用直角转弯判断是否允许运行：只在 FINISH 阶段（未配置任务时保持老行为） */
static int Task_TurnLogicEnabled(void) {
    if (s_mission_enabled) {
        return (s_phase == TASK_PHASE_FINISH);
    }
    return !Task_Circle_SuppressTurn();
}

/* 启动一次原地转弯，并允许按次覆盖角速度/时长。
 *
 *   wz     本次转弯角速度 rad/s（正值，方向由 left 决定）；传 <=0 用默认值
 *   time_s 本次转弯时长 秒；传 <=0 用默认值
 *
 * 超时会跟着时长一起顺延（保持 app_config 里默认的"超时-时长"余量），
 * 避免把时长调长之后反而先撞到超时停车。
 * 每次调用都从默认值重新算，所以覆盖只对这一次转弯有效。 */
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
    s_turn_delay_time = 45;
    s_turn_timer = 0.0f;
    Tracking_PID_Reset();
    s_state = left ? TASK_TURN_LEFT : TASK_TURN_RIGHT;
}

/* 用默认角速度/时长启动转弯 */
static void Task_StartTurn(int left) {
    Task_StartTurnEx(left, 0.0f, 0.0f);
}

/* 阶段机推进一拍：只在 LINE_FOLLOW 时调用 */
static void Task_Phase_Tick(TaskGrayState_t gray) {
    if (!s_mission_enabled) {
        return;
    }

    switch (s_phase) {

    case TASK_PHASE_ROUTE_SELECT:
        /* 见到 ALL 之前不判断：先老老实实循迹直行。
         * 必须"见过一次正常线"之后，Gray_All 才有资格被当成选路区，
         * 这样上电时车身压在哪块黑区上都不会误判。 */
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
            if (s_mission_cfg.route == 1U) {
                Task_StartTurn(1);          /* 1 号路：左转 90° */
            } else if (s_mission_cfg.route == 3U) {
                Task_StartTurn(0);          /* 3 号路：右转 90° */
            }
            /* 2 号路：直行，不做动作 */
            s_phase = TASK_PHASE_ROUTE_RUN;
        }
        break;

    case TASK_PHASE_ROUTE_RUN:
        if (s_mission_cfg.route == 1U) {
            if (gray == TaskGray_TurnRight) {
                if (s_phase_cnt < 65535U) { s_phase_cnt++; }
            } else {
                s_phase_cnt = 0U;
            }
            if (s_phase_cnt >= s_mission_cfg.confirm_n) {
                s_phase_cnt = 0U;
                Task_StartTurnEx(1,1.1f,1.1f);
                s_phase = TASK_PHASE_CIRCLE;
                Task_CircleReset();
            }
        } else if (s_mission_cfg.route == 3U) {
            /* TODO(3 号路)：实车确定交点图案后改这里。
             * 目前先按 1 号路的镜像处理：见到左直角 -> 左转 90°。 */
            if (gray == TaskGray_TurnLeft) {
                if (s_phase_cnt < 65535U) { s_phase_cnt++; }
            } else {
                s_phase_cnt = 0U;
            }
            if (s_phase_cnt >= s_mission_cfg.confirm_n) {
                s_phase_cnt = 0U;
                Task_StartTurnEx(0,0.3f,1.0f);
                s_phase = TASK_PHASE_CIRCLE;
                Task_CircleReset();
            }
        } else {
            /* 2 号路：末尾中间 3 路压黑 -> 直行，直接进圆检测 */
            if (BSP_Gray_MidThree()) {
                if (s_phase_cnt < 65535U) { s_phase_cnt++; }
            } else {
                s_phase_cnt = 0U;
            }
            if (s_phase_cnt >= s_mission_cfg.confirm_n) {
                s_phase_cnt = 0U;
                s_phase = TASK_PHASE_CIRCLE;
                Task_CircleReset();
            }
        }
        break;

    case TASK_PHASE_CIRCLE:
        if (s_circle_state == CIRCLE_DONE) {
            s_phase = TASK_PHASE_FINISH;
            /* 交给通用直角判断前，先要求"看到正常直线 10 拍"才允许转 */
            s_turn_confirm = 0U;
            s_turn_arm = 0U;
            s_arm_count = 0U;
        }
        break;

    case TASK_PHASE_FINISH:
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
        clear();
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
    clear();
}

BodyVel_t Task_Update(float dt, TaskGrayState_t gray, float gray_weight,
                      GrayCirclePattern_t circle_pattern) {
    BodyVel_t out = { 0.0f, 0.0f, 0.0f };

    /* 边沿检测每拍都做（转弯期间也做），圆状态机只在循迹时推进 */
    int tangent_edge = Circle_TangentEdge(circle_pattern);
    if (s_state == TASK_LINE_FOLLOW) {
        if (Task_CirclePhaseActive()) {
            Task_Circle_Tick(dt, tangent_edge);
        }
        Task_Phase_Tick(gray);      /* 可能启动一次转弯，或切到下一阶段 */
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

        if (s_turn_arm != 0U && s_turn_confirm >= 8U) {
            Task_StartTurn(gray == TaskGray_TurnLeft);
        }
        break;

    case TASK_TURN_LEFT:
        if (s_turn_delay_time > 0) {
            out.vx = s_line_vx;
            s_turn_delay_time -= 1;
            break;
        }
        out = Task_TurnTick(dt, s_turn_wz);

        break;

    case TASK_TURN_RIGHT:
            if (s_turn_delay_time > 0) {
                out.vx = s_line_vx;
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
    if (!s_circle_enabled || !Task_CirclePhaseActive()) {
        return Gray_WeightMode_Straight;
    }
    if (s_circle_state == CIRCLE_HOLD || s_circle_state == CIRCLE_RUN) {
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