//
// Created by 刘宇翔 on 2026/11/12.
//
// 2026-11-21 合并说明：本地(视觉观测+串口初始化) 与 远程1.5.1(四方向测试、
// 左右分参数、DRV/ENC取反宏、AT8236最小占比修正) 冲突，此版本为两边合并结果。
// 当前默认行为 = 队友的四方向自动测试；循迹/状态机链路待灰度标定后再切回。

#include "Motion.h"
#include "main.h"
#include "bsp_motor.h"
#include "components_PID.h"
#include "app_config.h"
#include "components_mecanum.h"
#include "components_Tracking_PID.h"
#include "bsp_Grayscale.h"
#include "bsp_vision_uart.h"
#include "components_Task.h"      /* 循迹/转弯状态机（components 层，参数经 Task_Init 注入） */
#include "components_ramp.h"      /* 目标速度限加速度（切回循迹链路时用） */
#include "components_filter.h"    /* 转速反馈低通（Kd 非 0 的前提） */

volatile float Motor_Speed[MECANUM_WHEEL_COUNT];
float wheel_rpm[MECANUM_WHEEL_COUNT];
volatile float Output[4];

/* ---- 视觉数据观测口 ----
 * Vision_GetColor/GetDigit 返回的是"最后一次收到的值"，没有时间戳，
 * 可能是旧数据；做任务切换判断时要自行加防抖和超时。 */
volatile uint8_t Vision_Color = 0xFF;  /* 0x01红 0x02黄 0x03绿 0x00灭 0xFF未收到 */
volatile uint8_t Vision_Digit = 0;     /* 1~9，0=未识别 */

/* 灰度观测口 */
volatile int Gray_Choice_Val = 0;      /* 1直 2右 3左 */
volatile int Gray_Bits_Val = 0;        /* 1 =压黑线 */
volatile float Gray_Weight_Val = 0.0f; /* 左偏为正/右偏为负 */
volatile int Task_State_Val = 0;       /* 状态机状态：0循迹 1左转 2右转 3超时停车 */
volatile uint32_t Gray_Turn_Count_Val = 0; /* 已完成的直角转弯次数 */
volatile int Gray_Circle_Pat_Val = 0;      /* 圆特征：0不是切点 1切点（右+中同时压黑） */
volatile int Gray_Circle_State_Val = 0;    /* 圆状态：0未武装 1已武装 2调试停车 3圈上 4已出圈 */
volatile int Circle_Cfg_Err = 0;           /* 1 = 圆参数注入失败（正常应为 0） */
volatile int Task_Phase_Val = 0;           /* 任务阶段：0选路 1沿路 2圆 3跑完 */
volatile int Mission_Cfg_Err = 0;          /* 1 = 路线参数注入失败（正常应为 0） */
volatile int Route_Val = 0;                /* 状态机里实际生效的路线号（0=未启用） */

/* ---- 算法模块实例（components 层：参数全来自 app_config.h）---- */
static VelRamp_t s_vel_ramp;                       /* 车体目标速度斜坡 */
static LPF_t     s_speed_lpf[MECANUM_WHEEL_COUNT]; /* 每轮转速反馈低通 */

int choose_way = 0;

/* ---- 圆（相切环）识别参数，全部来自 app_config.h 第9节 ---- */
static const TaskCircleCfg_t s_circle_cfg = {
    .min_loop_ms      = CFG_CIRCLE_MIN_LOOP_MS,
    .max_loop_ms      = CFG_CIRCLE_MAX_LOOP_MS,
    .debug_stop_ms    = CFG_CIRCLE_DEBUG_STOP_MS,
    .enter_timeout_ms = CFG_CIRCLE_ENTER_TIMEOUT_MS,
    .enter_splits     = CFG_CIRCLE_ENTER_SPLITS,
    .exit_splits      = CFG_CIRCLE_EXIT_SPLITS,
};

static TaskMissionCfg_t s_mission_cfg = {
    .route     = CFG_ROUTE,
    .confirm_n = CFG_ROUTE_CONFIRM_N,
    .finish_vx = CFG_FINISH_VX,
};

void Motor_Get_Speed(int id) {
    Motor_Speed[id] = BSP_Motor_GetSpeedRpm(id);
}

void Motor_Init(void) {
    BSP_Motor_Init();
    BSP_Gray_Init();

    for (int i = 0; i < 4; i++) {
        BSP_Motor_SetDriveInvert(i, ((CFG_DRIVE_INVERT_MASK >> i) & 1U) != 0U);
        BSP_Motor_SetEncoderInvert(i, ((CFG_ENC_INVERT_MASK >> i) & 1U) != 0U);
        float kp = (i == 0 || i == 1) ? CFG_PID_KP_LEFT : CFG_PID_KP_RIGHT;
        float ki = (i == 0 || i == 1) ? CFG_PID_KI_LEFT : CFG_PID_KI_RIGHT;
        PID_Init(kp, ki, CFG_PID_KD, CFG_PID_INTEGRAL_MAX, CFG_PID_OUTPUT_MAX, i);
        LPF_Init(&s_speed_lpf[i], CFG_SPEED_LPF_HZ, CFG_CTRL_HZ);
    }

    Mecanum_Init(0.026f, 0.0575f, 0.09f);
    Tracking_PID_Init(CFG_Tracking_PID_KP, CFG_Tracking_PID_KI);
    Task_Init(CFG_LINE_VX, CFG_TURN_WZ, CFG_TURN_TIME_S, CFG_TURN_TIMEOUT_S);  /* 状态机参数注入 */
    /* 参数表是编译期常量，正常不会失败；失败时圆识别自动关闭，其余逻辑照原样跑 */
    Circle_Cfg_Err = (Task_CircleConfig(&s_circle_cfg) != 0) ? 1 : 0;
    /* 路线参数：失败时阶段机不启动，退回"圆+直角都常开"的老行为 */
    choose_way = 3;
    s_mission_cfg.route = choose_way;
    Mission_Cfg_Err = (Task_MissionConfig(&s_mission_cfg) != 0) ? 1 : 0;
    VelRamp_Init(&s_vel_ramp, CFG_ACC_LINEAR, CFG_ACC_ANGULAR);
    VisionUart_Init();
}

void Motor_Running(void) {
    Tracking_Motion();
}

static TaskGrayState_t Gray_Map(int bsp_choice) {
    switch (bsp_choice) {
    case Gray_Straight:  return TaskGray_Straight;
    case Gray_TurnLeft:  return TaskGray_TurnLeft;
    case Gray_TurnRight: return TaskGray_TurnRight;
        case Gray_ALL:   return TaskGray_All;
    default:             return TaskGray_Lost;
    }
}

void Tracking_Motion(void) {
    BSP_Motor_Update();
    for (int i = 0; i < 4; i++) {
        Motor_Get_Speed(i);
    }
    Vision_Color = Vision_GetColor();
    Vision_Digit = Vision_GetDigit();


    Gray_Choice_Val = BSP_Gray_Choice();
    Gray_Bits_Val = 0;
    for (int i = 0; i < 5; i++) {
        if (Gray_Check[i]) {
            Gray_Bits_Val |= (1 << i);
        }
    }
    /* 圆特征分类只读本拍掩码，必须紧跟在 BSP_Gray_Choice() 之后 */
    GrayCirclePattern_t circle_pat = BSP_Gray_CirclePattern();
    Gray_Circle_Pat_Val = (int)circle_pat;
    /* 权重模式由状态机决定：圆上会换成忽略最左探头的那张表（切换有 1 拍延迟） */
    Gray_Weight_Val = BSP_Gray_Weight(Task_GetWeightMode());
    Gray_Turn_Count_Val = BSP_Gray_TurnCountGet();
    BodyVel_t target = Task_Update(CFG_CTRL_DT,
                                   Gray_Map(Gray_Choice_Val),
                                   Gray_Weight_Val,
                                   circle_pat);
    Task_State_Val = (int)Task_GetState();
    Task_Phase_Val = (int)Task_GetPhase();
    Route_Val = (int)Task_GetRoute();
    Gray_Circle_State_Val = (int)Task_GetCircleState();
    BodyVel_t cmd;
    VelRamp_Update(&s_vel_ramp, &target, CFG_CTRL_DT, &cmd);
    Mecanum_InverseLimited(cmd.vx, cmd.vy, cmd.wz, CFG_WHEEL_MAX_RPM, wheel_rpm);

    for (int i = 0; i < 4; i++) {
        float spd = LPF_Update(&s_speed_lpf[i], Motor_Speed[i]);
        float out = PID_Calc(wheel_rpm[i], spd, CFG_CTRL_DT, i);

        /* 输出方向保护：目标为正时不输出负占空比（反之亦然） */
        if (wheel_rpm[i] > 0.0f && out < 0.0f) out = 0.0f;
        if (wheel_rpm[i] < 0.0f && out > 0.0f) out = 0.0f;

        Output[i] = out;
        BSP_Motor_SetDuty(i, out);
    }
}

void update_choose(int way) {
    choose_way = way;
    Task_MissionConfig(&s_mission_cfg);
}

