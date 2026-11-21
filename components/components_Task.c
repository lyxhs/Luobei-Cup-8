//
// Created by KoiAppler on 2026/11/20.
//

#include "components_Task.h"
#include "components_Tracking_PID.h"

/* 行为参数 */
static float s_line_vx;       /* 循迹前进速度 m/s */
static float s_turn_wz;       /* 原地转弯角速度 rad/s */
static float s_turn_timeout;  /* 转弯超时秒数 */

static TaskState_t s_state = TASK_LINE_FOLLOW;
static float s_turn_timer = 0.0f;   /* 转弯已持续时间/秒 */


/* 注入行为参数 */
void Task_Init(float line_vx, float turn_wz, float turn_timeout_s) {
    s_line_vx = line_vx;
    s_turn_wz = turn_wz;
    s_turn_timeout = turn_timeout_s;
    s_state = TASK_LINE_FOLLOW;
    s_turn_timer = 0.0f;
    Tracking_PID_Reset();
}

/* 转弯一拍：原地自转并计时，超时就停 */
static BodyVel_t Task_TurnTick(float dt, float wz) {
    BodyVel_t out = { 0.0f, 0.0f, wz };
    s_turn_timer += dt;
    if (s_turn_timer > s_turn_timeout) {
        s_state = TASK_STOP;
    }
    return out;
}

/* 转弯结束后清循迹积分，防止旧积分让vy突跳 */
static void Task_ExitTurn(void) {
    s_state = TASK_LINE_FOLLOW;
    Tracking_PID_Reset();
}

BodyVel_t Task_Update(float dt, TaskGrayState_t gray, float gray_weight) {
    BodyVel_t out = { 0.0f, 0.0f, 0.0f };

    switch (s_state) {

    case TASK_LINE_FOLLOW:
        out.vx = s_line_vx;
        if (gray == TaskGray_Straight) {
            out.vy = Tracking_PID_Calc(0, gray_weight, dt);
        }
        if (gray == TaskGray_TurnLeft) {
            s_state = TASK_TURN_LEFT;
            s_turn_timer = 0.0f;
            Tracking_PID_Reset();
        } else if (gray == TaskGray_TurnRight) {
            s_state = TASK_TURN_RIGHT;
            s_turn_timer = 0.0f;
            Tracking_PID_Reset();
        }
        break;

    case TASK_TURN_LEFT:
        out = Task_TurnTick(dt, s_turn_wz);
        if (gray == TaskGray_Straight) {
            Task_ExitTurn();
        }
        break;

    case TASK_TURN_RIGHT:
        out = Task_TurnTick(dt, -s_turn_wz);
        if (gray == TaskGray_Straight) {
            Task_ExitTurn();
        }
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
