//
// Created by KoiAppler on 2026/11/20.
//

#include "components_Task.h"
#include "components_Tracking_PID.h"
#include "bsp_Grayscale.h"

#include <stdint.h>

/* 行为参数 */
static float s_line_vx;       /* 循迹前进速度 m/s */
static float s_turn_wz;       /* 原地转弯角速度 rad/s */
static float s_turn_time;     /* 正常转弯时长（约90°）秒 */
static float s_turn_timeout;  /* 转弯安全超时秒数 */

static TaskState_t s_state = TASK_LINE_FOLLOW;
static float s_turn_timer = 0.0f;   /* 转弯已持续时间/秒 */
static int s_turn_delay_time = 0;
static uint8_t s_turn_confirm = 0U; /* 路口确认计数，防正常压线误触发 */
static uint8_t s_turn_arm = 1U;     /* 转弯后重新武装：看到正常线才允许下一次 */
static uint8_t s_arm_count = 0U;

static void Task_ExitTurn(void);

/* 注入行为参数 */
void Task_Init(float line_vx, float turn_wz, float turn_time_s, float turn_timeout_s) {
    s_line_vx = line_vx;
    s_turn_wz = turn_wz;
    s_turn_time = turn_time_s;
    s_turn_timeout = turn_timeout_s;
    s_state = TASK_LINE_FOLLOW;
    s_turn_timer = 0.0f;
    s_turn_confirm = 0U;
    s_turn_arm = 1U;
    s_arm_count = 0U;
    Tracking_PID_Reset();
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
    clear();
}

BodyVel_t Task_Update(float dt, TaskGrayState_t gray, float gray_weight) {
    BodyVel_t out = { 0.0f, 0.0f, 0.0f };

    switch (s_state) {

    case TASK_LINE_FOLLOW:
        out.vx = s_line_vx;
        out.wz = Tracking_PID_Calc(0, gray_weight, dt)*6.3f;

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
            s_turn_confirm = 0U;
            s_turn_arm = 0U;
            s_turn_delay_time = 45;
            s_turn_timer = 0.0f;
            Tracking_PID_Reset();
            if (gray == TaskGray_TurnLeft) {
                s_state = TASK_TURN_LEFT;
            } else {
                s_state = TASK_TURN_RIGHT;
            }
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
