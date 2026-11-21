//
// Created by KoiAppler on 2026/11/20.
//

#include "app_task.h"
#include "app_config.h"
#include "bsp_Grayscale.h"
#include "components_Tracking_PID.h"

static TaskState_t s_state = TASK_LINE_FOLLOW;
static float s_turn_timer = 0.0f;   /* 转弯已持续时间/秒 */

void Task_Init(void) {
    s_state = TASK_LINE_FOLLOW;
    s_turn_timer = 0.0f;
    Tracking_PID_Reset();
}

/* 进入转弯状态（来源状态必然是 LINE_FOLLOW） */
static void Task_EnterTurn(TaskState_t st) {
    s_state = st;
    s_turn_timer = 0.0f;
    Tracking_PID_Reset();   /* 转弯期间循迹积分冻结会过期，清掉防 vy 突跳 */
}

void Task_Update(float dt, BodyVel_t *target_out) {
    target_out->vx = 0.0f;
    target_out->vy = 0.0f;
    target_out->wz = 0.0f;

    const int choice = BSP_Gray_Choice();

    switch (s_state) {

    case TASK_LINE_FOLLOW:
        target_out->vx = CFG_LINE_VX;
        if (choice == Gray_Straight) {
            /* 缓曲线循迹：权重平均给出连续偏移量，PID 输出 vy 修正 */
            target_out->vy = Tracking_PID_Calc(0, BSP_Gray_Weight(Gray_Straight), dt);
        }
        /* 急弯/路口：升级进转弯状态（非 Straight 时 vy 保持 0，别让旧修正带偏） */
        if (choice == Gray_TurnLeft) {
            Task_EnterTurn(TASK_TURN_LEFT);
        } else if (choice == Gray_TurnRight) {
            Task_EnterTurn(TASK_TURN_RIGHT);
        }
        break;

    case TASK_TURN_LEFT:
        target_out->wz = CFG_TURN_WZ;          /* 逆时针原地转 */
        s_turn_timer += dt;
        /* 退出条件：转过去后灰度重新压线（回 Straight） */
        if (BSP_Gray_Choice() == Gray_Straight) {
            s_state = TASK_LINE_FOLLOW;
            Tracking_PID_Reset();
        } else if (s_turn_timer > CFG_TURN_TIMEOUT_S) {
            s_state = TASK_STOP;               /* 超时保护 */
        }
        break;

    case TASK_TURN_RIGHT:
        target_out->wz = -CFG_TURN_WZ;         /* 顺时针原地转 */
        s_turn_timer += dt;
        if (BSP_Gray_Choice() == Gray_Straight) {
            s_state = TASK_LINE_FOLLOW;
            Tracking_PID_Reset();
        } else if (s_turn_timer > CFG_TURN_TIMEOUT_S) {
            s_state = TASK_STOP;
        }
        break;

    case TASK_STOP:
    default:
        /* 全零保持（已在函数入口清零）。锁定，重新上电退出。
         * ToDo: 视觉任务明确后在这里（或新增状态）接入颜色/数字触发的动作 */
        break;
    }
}

TaskState_t Task_GetState(void) {
    return s_state;
}
