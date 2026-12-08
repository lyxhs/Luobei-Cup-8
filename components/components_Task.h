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

/* 任务阶段。按实际赛道拓扑划分：
 *   起跑 → 横向分岔线（选路）→ 沿横线到端点转向上（ROUTE_RUN）
 *   → 折线/直通道（CHANNEL，默认只跑 PID）→ 汇合点进圆（CIRCLE）→ 出圈进隧道（FINISH） */
typedef enum {
    TASK_PHASE_ROUTE_SELECT = 0,  /* 等分岔横线（全黑），按路线号做第一个动作 */
    TASK_PHASE_ROUTE_RUN = 1,     /* 沿横线走，到端点按线形转向，进入通道 */
    TASK_PHASE_CIRCLE = 2,        /* 绕圆：PID 跟随 + 回到汇合点/超时出圈 */
    TASK_PHASE_FINISH = 3,        /* 出圈后：直角转弯开放，红绿灯生效 */
    TASK_PHASE_CHANNEL = 4,       /* 折线或直通道：默认禁原地转，只跑 PID */
    TASK_PHASE_MIDTHREE = 5       /* 已废弃，保留枚举避免调试口数值变化 */
} TaskPhase_t;

/**
 * 任务（路线）参数。
 * 不调用 Task_MissionConfig() 时，阶段机整体关闭，行为与原来完全一致。
 */
typedef struct {
    uint8_t route;      /* 路线号：1 = 左边通道，2 = 中间直行，3 = 右边通道 */
    uint8_t confirm_n;  /* 标记确认拍数（防抖），10ms/拍 */
    float   finish_vx;  /* 出圈后再转完一个直角弯的巡航速度 m/s（0 = 不提速） */
    uint16_t channel_min_ms;  /* 进通道后至少走这么久才允许判汇合点，防止把分岔线当汇合点 */
    uint8_t  channel_enter_n; /* 汇合点（中间三路黑 + 两端白）确认拍数 */
    uint8_t  channel_turn;    /* 1 = 折线段按直角原地转；0 = 纯 PID 跟折线 */
    uint16_t corner_guard_ms; /* 分岔转完后多久才允许判端点直角，避开拐角图案残留 */
    uint16_t turn_delay_n;    /* 转弯前保持直行的控制拍数（10ms/拍），让车身越过路口再原地转 */
    float    turn_creep_vx;   /* 转弯时叠加的前进速度 m/s：边走边转，探头才扫得到新线；0 = 原地转 */
    uint8_t  turn_on_n;       /* 转完后"中间探头重新压线"要连续几拍才算上线 */
    uint16_t lost_stop_ms;    /* 连续看不到黑线多久就停车保护（0 = 不启用） */
    uint16_t all_block_ms;    /* 见过 5 路全黑之后多久内禁止起转（0 = 不封锁） */
    float    track_gain;      /* 灰度偏移 -> 角速度 的换算系数（0 = 用默认 2.2） */
    uint8_t  turn_confirm_n;  /* "线拐到一侧"要连续几拍才认作路口（0 = 用默认 8） */
} TaskMissionCfg_t;

typedef struct {
    uint16_t min_loop_ms;      /* 绕圈最少多久才认"回到汇合点"，防止刚进圈就误判 */
    uint16_t max_loop_ms;      /* 兜底：绕这么久还没出圈就强制出圈 */
    uint16_t debug_stop_ms;    /* 调试：识别到汇合点后先停多少 ms（0 = 不停） */
    uint16_t junction_n;       /* 汇合点（5 路全黑）确认拍数；绕圈时同样用它判绕完一圈 */
    uint16_t enter_timeout_ms; /* 已废弃，保留字段避免上层初始化报错 */
    uint8_t  enter_splits;     /* 已废弃 */
    uint8_t  exit_splits;      /* 已废弃 */
    uint8_t  orbit_turn;       /* 1 = 进圆先转 90° 再跟线；0 = 直接跟线 */
    uint8_t  orbit_dir;        /* orbit_turn 有效时：1 = 左转进圈，0 = 右转进圈 */
    uint8_t  exit_dir;         /* 出圈转向：1 = 左转，0 = 右转（蓝方自动镜像） */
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

/** @brief 状态机内部实际持有的路线号（观测用，0 表示阶段机未启用） */
uint8_t Task_GetRoute(void);

/**
 * @brief  场地方位：0 = 红方，1 = 蓝方
 * @note   只影响"路线号 -> 向左还是向右"这一步。红外传感器读数是车身坐标，
 *         与站在哪个半场无关，所以这里不做任何传感器镜像。
 */
void    Task_SetSide(uint8_t side);
uint8_t Task_GetSide(void);

/** @brief 红绿灯是否已解锁：进圆、进 FINISH 或超时兜底之后为 1 */
uint8_t Task_GetLightArmed(void);

/** @brief 当前阶段已持续的毫秒数（观测/调参用） */
uint16_t Task_GetPhaseMs(void);

/**
 * @brief  运行中修改路线号（给视觉选路用）
 * @param  route 1=右转 2=直行 3=左转
 * @return 0 生效；-1 参数非法或已经过了选路阶段
 * @note   只允许在"选路阶段还没转弯"时改，避免跑一半换路线
 */
int Task_SetRoute(uint8_t route);

/**
 * @brief  原地保持：1 = 冻结状态机并输出零速度（红绿灯停车用），0 = 恢复
 * @note   保持期间所有计时和阶段都不推进，释放后从原处继续
 */
void Task_SetHold(uint8_t hold);

/** @brief 当前是否处于保持状态 */
uint8_t Task_GetHold(void);

void set_Vx(float vx);

#endif //COMPONENTS_COMPONENTS_TASK_H