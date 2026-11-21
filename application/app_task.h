//
// Created by KoiAppler on 2026/11/20.
//
// 状态说明：
//   LINE_FOLLOW  直线/缓曲线循迹：vx 前进 + 循迹 PID 输出 vy 横向修正。
//                缓弯就是靠 vy 连续修正"贴"过去的——权重平均天然给出偏移量，
//                这就是曲线循迹；只有急弯（多传感器同黑）才升级进转弯状态。
//   TURN_LEFT/RIGHT  路口急转弯：麦轮原地自转（vx=vy=0, wz=±CFG_TURN_WZ），
//                转到灰度重新压线（Choice 回到 Straight）即退出；
//                超时 CFG_TURN_TIMEOUT_S 强制停车，防原地无限打转。
//   STOP         保护停车（速度全零），锁定状态，重新上电/复位才能退出。
//

#ifndef APPLICATION_APP_TASK_H
#define APPLICATION_APP_TASK_H

#include "components_ramp.h"   /* BodyVel_t */

typedef enum {
    TASK_LINE_FOLLOW = 0,   /* 直线/缓曲线循迹 */
    TASK_TURN_LEFT,         /* 路口左转（原地逆时针，wz>0） */
    TASK_TURN_RIGHT,        /* 路口右转（原地顺时针，wz<0） */
    TASK_STOP               /* 超时保护停车（锁定） */
} TaskState_t;

/** @brief 初始化状态机（LINE_FOLLOW 起步） */
void Task_Init(void);

/**
 * @brief 状态机更新一拍，输出目标车体速度
 * @param dt          时间间隔，秒
 * @param target_out  输出目标速度（vx m/s、vy m/s、wz rad/s）
 */
void Task_Update(float dt, BodyVel_t *target_out);

/** @brief 当前状态（调试观测用） */
TaskState_t Task_GetState(void);

#endif //APPLICATION_APP_TASK_H
