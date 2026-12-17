//
// Created by KoiAppler on 2026/11/20.
//

#ifndef COMPONENTS_COMPONENTS_TASK_H
#define COMPONENTS_COMPONENTS_TASK_H

#include <stdint.h>

#include "components_ramp.h"
#include "bsp_Grayscale.h"   /* GrayCirclePattern_t / GrayWeightMode_t */

/* 灰度状态，具体由接受的传感器数值决定 */
typedef enum {
    TaskGray_Straight = 0,  /* 中线在正下方 */
    TaskGray_TurnLeft,      /* 左转路口 */
    TaskGray_TurnRight,     /* 右转路口 */
    TaskGray_Lost,           /* 丢线 */
    TaskGray_All
} TaskGrayState_t;

typedef enum {
    TASK_LINE_FOLLOW = 0,   /* 直线/缓曲线循迹 */
    TASK_TURN_LEFT,         /* 左转（原地逆时针） */
    TASK_TURN_RIGHT,        /* 右转（原地顺时针） */
    TASK_STOP               /* 超时保护停车（锁定，复位后退出） */
} TaskState_t;

/* 圆（相切环）识别状态，仅用于观测/调试 */
typedef enum {
    CIRCLE_ARMED = 0,  /* 已武装，等待"分开"图案（上电即进入） */
    CIRCLE_HOLD,       /* 调试：识别到进圈后原地停车，便于确认识别点 */
    CIRCLE_RUN,        /* 圈上行驶 */
    CIRCLE_DONE        /* 已出圈（本场地只转一次，之后不再理会） */
} TaskCircleState_t;

/* 任务阶段：把"选路 -> 沿路 -> 跑圆 -> 跑完"分开。
 * 圆检测只在 CIRCLE 阶段生效，直角检测只在 FINISH 阶段生效，互不干扰。 */
typedef enum {
    TASK_PHASE_ROUTE_SELECT = 0,  /* 等 Gray_All，按 route 执行第一条路 */
    TASK_PHASE_ROUTE_RUN,         /* 沿选定路线走，等下一次转弯/直行标记 */
    TASK_PHASE_CIRCLE,            /* 只检测圆，直角转弯判断关闭 */
    TASK_PHASE_FINISH,            /* 圆跑完，交给通用直角转弯判断 */
    TASK_PHASE_MIDTHREE           /* 2 号路：等中间三路压黑的分段标记 */
} TaskPhase_t;

/**
 * 任务（路线）参数。不调用 Task_MissionConfig() 时阶段机整体关闭。
 */
typedef struct {
    uint8_t route;      /* 路线号：1 = 左，2 = 直行，3 = 右（蓝方自动镜像） */
    uint8_t confirm_n;  /* 标记确认拍数（防抖），10ms/拍 */
    float   finish_vx;  /* 出圈后再转完一个直角弯的巡航速度 m/s（0 = 不提速） */
    uint16_t route_start_guard_ms; /* 车正式开始移动后多久内不检测选路 ALL（0 = 不封锁） */
    uint16_t route3_first_tan_ms;  /* 3 号路过交汇点后多久没检测到第 1 个切点就自动认为已检测到（0 = 关闭） */
    uint16_t route_run_guard_ms; /* 选路完成后多久内禁止判交汇点（0 = 不封锁） */
    uint16_t route_all_guard_ms; /* 选路 ALL 之后多久内禁止通用直角判据（0 = 不封锁） */
} TaskMissionCfg_t;

/**
 * 圆（相切环）识别参数。数值由 app_config.h 第 9 节注入。
 * 场地模型：直线和圆之间隔了一段过渡弧，进圈要经过两次"分开"图案。
 * 时间单位 ms。
 */
typedef struct {
    uint16_t min_loop_ms;      /* 出圈两次"分开"之间的最短间隔，防止抖动误判 */
    uint16_t max_loop_ms;      /* 兜底：一直没出圈也别把所有逻辑卡在 RUN */
    uint16_t debug_stop_ms;    /* 调试：识别到进圈先停车多少 ms（0 = 正常跑） */
    uint16_t tan3_stop_ms;     /* 调试：第 3 条切线成立后原地暂停多少 ms（0 = 正常跑） */
    uint16_t enter_timeout_ms; /* 第 1 次分开后多久还没等到第 2 次，就判为假分开并恢复 */
    uint8_t  enter_splits;     /* 进圈要连续检测到几次"分开"（本场地=2） */
    uint8_t  exit_splits;      /* 出圈要连续检测到几次"分开"（本场地=2） */
    uint8_t  exit_total_n;     /* 进圈之后再数几个切线算出口 */
    uint16_t tan_min_gap_ms;   /* 两次"有效切线"之间的最小间隔 ms（0 = 不限制） */
    uint16_t exit_guard_ms;    /* 出圈后多久内禁止通用直角判据 ms */
} TaskCircleCfg_t;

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
 * @brief  注入圆识别参数并复位圆状态机
 * @param  cfg 参数表指针，初始化阶段调用一次，必须有效
 * @return 0  注入成功
 * @return -1 参数为空：圆识别保持关闭，循迹/直角转弯照原逻辑工作（不会跑飞）
 */
int Task_CircleConfig(const TaskCircleCfg_t *cfg);

/**
 * @brief  注入路线参数并复位阶段机
 * @param  cfg 参数表指针，初始化阶段调用一次，必须有效
 * @return 0  注入成功
 * @return -1 参数为空：阶段机保持关闭，行为退回"圆检测常开 + 直角检测常开"
 */
int Task_MissionConfig(const TaskMissionCfg_t *cfg);

/**
 * @brief  状态机推进一拍
 * @param  dt            时间间隔 秒
 * @param  gray          当前灰度状态
 * @param  gray_weight   灰度加权偏移（请用 BSP_Gray_Weight(Task_GetWeightMode()) 取，
 *                       圆上会自动切到忽略最左探头的权重表）
 * @param  circle_pattern 当前拍的圆特征（BSP_Gray_CirclePattern()）
 * @return 目标车体速度（vx/vy m/s，wz rad/s）
 */
BodyVel_t Task_Update(float dt, TaskGrayState_t gray, float gray_weight,
                      GrayCirclePattern_t circle_pattern);

/** @brief 读取当前状态 */
TaskState_t Task_GetState(void);

/** @brief 当前应使用的灰度加权模式（给 app 层选权重表，切换有 1 拍延迟） */
GrayWeightMode_t Task_GetWeightMode(void);

/** @brief 圆识别状态（观测用） */
TaskCircleState_t Task_GetCircleState(void);

/** @brief 任务阶段（观测用） */
TaskPhase_t Task_GetPhase(void);

/** @brief 当前阶段已持续毫秒（观测用） */
uint16_t Task_GetPhaseMs(void);

/** @brief 状态机内部实际持有的路线号（观测用，0 表示阶段机未启用） */
uint8_t Task_GetRoute(void);

/**
 * @brief  设定路线号（号码牌识别出来后调用），同时复位阶段机到选路
 * @return 0 设置成功；-1 参数越界
 */
int Task_SetRoute(uint8_t route);

/** @brief 场地红蓝方：0 = 红方，1 = 蓝方（只翻转选路左右，不改车身坐标判断） */
void    Task_SetSide(uint8_t side);
uint8_t Task_GetSide(void);

/** @brief 原地保持：1 = 冻结状态机并输出零速度（等号码牌、红绿灯停车时用） */
void    Task_SetHold(uint8_t hold);
uint8_t Task_GetHold(void);

/** @brief 红绿灯闸门是否已解锁（进入 CIRCLE 阶段后置 1） */
uint8_t Task_GetLightArmed(void);

void set_Vx(float vx);

#endif //COMPONENTS_COMPONENTS_TASK_H
