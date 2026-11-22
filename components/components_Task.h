//
// Created by KoiAppler on 2026/11/20.
//

#ifndef COMPONENTS_COMPONENTS_TASK_H
#define COMPONENTS_COMPONENTS_TASK_H

#include "components_ramp.h"

/* 灰度状态，具体由接受的传感器数值决定 */
typedef enum {
    TaskGray_Straight = 0,  /* 中线在正下方 */
    TaskGray_TurnLeft,      /* 左转路口 */
    TaskGray_TurnRight,     /* 右转路口 */
    TaskGray_Lost           /* 丢线 */
} TaskGrayState_t;

typedef enum {
    TASK_LINE_FOLLOW = 0,   /* 直线/缓曲线循迹 */
    TASK_TURN_LEFT,         /* 左转（原地逆时针） */
    TASK_TURN_RIGHT,        /* 右转（原地顺时针） */
    TASK_STOP               /* 超时保护停车（锁定，复位后退出） */
} TaskState_t;

/**
 * @brief  注入行为参数并复位到 LINE_FOLLOW
 * @param  line_vx        循迹前进速度 m/s
 * @param  turn_wz        原地转弯角速度 rad/s（左转 +、右转 -）
 * @param  turn_time_s    正常转弯时长秒（约90°，到时自动回到循迹）
 * @param  turn_timeout_s 转弯安全超时秒数（超过则停车保护）
 * @note   循迹 PID 参数由调用方另行 Tracking_PID_Init() 注入
 */
void Task_Init(float line_vx, float turn_wz, float turn_time_s, float turn_timeout_s);

/**
 * @brief  状态机推进一拍
 * @param  dt          时间间隔 秒
 * @param  gray        当前灰度状态
 * @param  gray_weight 灰度加权偏移量（仅 Straight 状态使用）
 * @return 目标车体速度（vx/vy m/s，wz rad/s）
 */
BodyVel_t Task_Update(float dt, TaskGrayState_t gray, float gray_weight);

/** @brief 读取当前状态 */
TaskState_t Task_GetState(void);

#endif //COMPONENTS_COMPONENTS_TASK_H
