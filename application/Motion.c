//
// Created by 刘宇翔 on 2026/11/12.
//

#include "Motion.h"
#include "main.h"
#include "bsp_motor.h"
#include "components_PID.h"
#include "app_config.h"
#include "components_mecanum.h"
#include "components_Tracking_PID.h"
#include "bsp_Grayscale.h"
#include "bsp_vision_uart.h"
#include "components_vision.h"   /* 视觉防抖 + 选路判断 */
#include "bsp_rc_link.h"          /* LoRa 遥控接收 */
#include "bsp_imu.h"              /* BMI088 陀螺仪（转弯角度闭环） */
#include "bsp_servo.h"            /* 总线舵机 */
#include "components_Task.h"      /* 循迹/转弯状态机（components 层，参数经 Task_Init 注入） */
#include "components_ramp.h"      /* 目标速度限加速度（切回循迹链路时用） */
#include "components_filter.h"    /* 转速反馈低通（Kd 非 0 的前提） */

volatile float Motor_Speed[MECANUM_WHEEL_COUNT];
float wheel_rpm[MECANUM_WHEEL_COUNT];
volatile float Output[4];

/* ---- 视觉数据观测口 ----
 * Vision_GetColor/GetDigit 返回的是"最后一次收到的值"，没有时间戳，
 * 可能是旧数据；做任务切换判断时要自行加防抖和超时。 */

/* ---- 视觉联动观测口 ---- */
volatile int Vis_Color_Val = 0;         /* 防抖后颜色：0灭/1红/2绿/3黄 */
volatile int Vis_Digit_Val = 0;         /* 已确认的数字，0=没有 */
volatile int Vis_Alive_Val = 0;         /* 1 = 视觉还在发数据 */
volatile uint32_t Vis_Frames_Val = 0;   /* 累计收到的帧数 */
volatile int Light_Hold_Val = 0;        /* 1 = 正在因红灯停车 */
volatile int Route_Src_Val = 0;         /* 0=等号码牌 1=按号码牌选路 2=超时按回退路线 */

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

/* 遥控观测口 */
volatile int Rc_Alive_Val = 0;             /* 1 = 300ms 内收到过 LoRa 有效帧 */
volatile int Rc_Mode_Val = 0;              /* 0待机 1自动 2手动 */
volatile uint32_t Rc_Frames_Val = 0;       /* 累计有效帧数（CRC通过） */
volatile uint32_t Rc_CrcErr_Val = 0;       /* 累计CRC错误帧数 */

/* BMI088 观测口 */
volatile float Imu_Gz_Val = 0.0f;          /* Z 轴角速度 度/秒（已减零偏） */
volatile float Imu_Angle_Val = 0.0f;       /* Z 轴连续积分角度 度（调试用，看转动前后差值） */
volatile int Imu_Ready_Val = 0;            /* 1 = IMU 初始化成功 */
volatile int Imu_InitErr_Val = 0;          /* BSP_IMU_Init 返回的错误码 */
volatile int Imu_AccId_Val = 0;            /* 加速度计 CHIP_ID，正常 0x1E */
volatile int Imu_GyrId_Val = 0;            /* 陀螺仪 CHIP_ID，正常 0x0F */

/* ---- 算法模块实例（components 层：参数全来自 app_config.h）---- */
static VelRamp_t s_vel_ramp;                       /* 车体目标速度斜坡 */
static LPF_t     s_speed_lpf[MECANUM_WHEEL_COUNT]; /* 每轮转速反馈低通 */

/* 轮位 -> 电机编号。mecanum 的下标是物理轮位（左前/右前/左后/右后），
 * 板上电机编号 M1~M4 是另一个顺序（右边=M1/M2，左边=M3/M4），
 * 必须过这层映射，否则转向相反、闭环发散成原地打转。数值见 app_config.h。 */
static const uint8_t s_wheel_to_motor[MECANUM_WHEEL_COUNT] =
{
    [MECANUM_WHEEL_FL] = CFG_MAP_FL,
    [MECANUM_WHEEL_RL] = CFG_MAP_RL,
    [MECANUM_WHEEL_FR] = CFG_MAP_FR,
    [MECANUM_WHEEL_RR] = CFG_MAP_RR,
};

int choose_way = 0;

static const TaskCircleCfg_t s_circle_cfg = {
    .min_loop_ms      = CFG_CIRCLE_MIN_LOOP_MS,
    .max_loop_ms      = CFG_CIRCLE_MAX_LOOP_MS,
    .debug_stop_ms    = CFG_CIRCLE_DEBUG_STOP_MS,
    .enter_timeout_ms = CFG_CIRCLE_ENTER_TIMEOUT_MS,
    .enter_splits     = CFG_CIRCLE_ENTER_SPLITS,
    .exit_splits      = CFG_CIRCLE_EXIT_SPLITS,
};

static TaskMissionCfg_t s_mission_cfg = {
    .route     = CFG_ROUTE_DEFAULT,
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
    Circle_Cfg_Err = (Task_CircleConfig(&s_circle_cfg) != 0) ? 1 : 0;
    choose_way = CFG_ROUTE_DEFAULT;
    s_mission_cfg.route = choose_way;
    Mission_Cfg_Err = (Task_MissionConfig(&s_mission_cfg) != 0) ? 1 : 0;
    VelRamp_Init(&s_vel_ramp, CFG_ACC_LINEAR, CFG_ACC_ANGULAR);
    VisionUart_Init();
    Vision_Init();
    BSP_Rc_Init();
    Imu_InitErr_Val = (int)BSP_IMU_Init();
    Imu_Ready_Val = (int)BSP_IMU_IsReady();
    BSP_IMU_ZeroGyro();               /* 上电静止时校准零偏 */
    ImuId_t imu_id = BSP_IMU_ReadId();
    Imu_AccId_Val = (int)imu_id.acc_id;
    Imu_GyrId_Val = (int)imu_id.gyro_id;

    Servo_Init();                     /* 探测舵机 ID 1~4 并读模式 */
    Servo_SetAngle(2u,135.0f,2000);
    //Servo_SetAngle(4u,135.0f,2000);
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

static uint8_t Rc_EffectiveMode(RcLinkData_t rc) {
    static uint8_t s_effective = RC_MODE_AUTO;
    static uint8_t s_stick_manual = 0;
    static uint32_t s_center_since = 0;
    static uint32_t s_lost_since = 0;

    if (rc.alive != 0u) {
        s_lost_since = 0;
        if (rc.mode_seen != 0u) {
            s_effective = rc.mode;                 /* 收到模式帧就以帧为准 */
        } else {
            int32_t stick2 = (int32_t)rc.vx * rc.vx
                           + (int32_t)rc.vy * rc.vy
                           + (int32_t)rc.w  * rc.w;
            int32_t th2 = (int32_t)CFG_RC_TAKEOVER_TH * CFG_RC_TAKEOVER_TH;
            if (stick2 > th2) {
                s_stick_manual = 1;
                s_center_since = 0;
            } else if (s_stick_manual != 0u) {
                if (s_center_since == 0u) {
                    s_center_since = HAL_GetTick();
                }
                if ((HAL_GetTick() - s_center_since) >= CFG_RC_TAKEBACK_MS) {
                    s_stick_manual = 0;
                    s_center_since = 0;
                }
            }
            s_effective = s_stick_manual ? RC_MODE_MANUAL : RC_MODE_AUTO;
        }
        return s_effective;
    }

    /* 失联：先停车，宽限期过后回自动循迹 */
    if (s_lost_since == 0u) {
        s_lost_since = HAL_GetTick();
        if (s_lost_since == 0u) {
            s_lost_since = 1u;
        }
    }
    if ((HAL_GetTick() - s_lost_since) >= CFG_RC_LOST_STOP_MS) {
        s_effective = RC_MODE_AUTO;
    } else {
        s_effective = RC_MODE_STANDBY;
    }
    return s_effective;
}

static uint8_t Light_Gate(VisionState_t vis) {
    static uint8_t s_hold = 0;

    if (vis.alive == 0u) {          /* 视觉掉线按无灯处理，不拦车 */
        s_hold = 0;
        return 0;
    }
    if (CFG_VISION_LIGHT_ENABLE == 0 || Task_GetPhase() != TASK_PHASE_FINISH) {
        s_hold = 0;
        return 0;
    }
    if (vis.color == VISION_COLOR_RED) {
        s_hold = 1;
    } else if (vis.color == VISION_COLOR_GREEN) {
        s_hold = 0;
    }
    return s_hold;
}

void Tracking_Motion(void) {
    BSP_Motor_Update();
    for (int i = 0; i < 4; i++) {
        Motor_Get_Speed(i);
    }

    ImuData_t imu = BSP_IMU_Read();
    if (imu.valid != 0U) {
        Imu_Gz_Val = imu.gz_dps;
        Imu_Angle_Val += imu.gz_dps * CFG_CTRL_DT;
    }

    Vision_Update();
    VisionState_t vis = Vision_Get();
    Vis_Color_Val = (int)vis.color;
    Vis_Digit_Val = (int)vis.digit;
    Vis_Alive_Val = (int)vis.alive;
    Vis_Frames_Val = vis.frames;


    Gray_Choice_Val = BSP_Gray_Choice();
    Gray_Bits_Val = 0;
    for (int i = 0; i < 5; i++) {
        if (Gray_Check[i]) {
            Gray_Bits_Val |= (1 << i);
        }
    }
    GrayCirclePattern_t circle_pat = BSP_Gray_CirclePattern();
    Gray_Circle_Pat_Val = (int)circle_pat;
    Gray_Weight_Val = BSP_Gray_Weight(Task_GetWeightMode());
    Gray_Turn_Count_Val = BSP_Gray_TurnCountGet();
    BSP_Rc_Task();
    Servo_Task();                     /* 舵机指令队列 */
#if CFG_SERVO_SWEEP_TEST
    {   /* 自检：1 号 30°/150° 来回摆，确认通路 */

    }
#endif
    RcLinkData_t rc = BSP_Rc_Get();
    Rc_Alive_Val = (int)rc.alive;
    Rc_Mode_Val = (int)rc.mode;
    Rc_Frames_Val = rc.frames;
    Rc_CrcErr_Val = rc.crc_err;
    uint8_t rc_mode = Rc_EffectiveMode(rc);
#if CFG_VISION_DEBUG
    rc_mode = RC_MODE_STANDBY;        /* 台架模式：不看遥控，只跟红绿灯 */
#endif
    static uint8_t s_prev_rc_mode = RC_MODE_AUTO;
    static uint32_t s_route_t0 = 0;

    BodyVel_t target = { 0.0f, 0.0f, 0.0f };
    uint8_t light_hold = 0;
    if (rc_mode == RC_MODE_AUTO) {
        if (s_prev_rc_mode != RC_MODE_AUTO) {
            Task_Init(CFG_LINE_VX, CFG_TURN_WZ, CFG_TURN_TIME_S, CFG_TURN_TIMEOUT_S);
            s_route_t0 = HAL_GetTick();
            Route_Src_Val = 0;          /* 每次进自动都重新选路 */
        }
        uint8_t route_wait = 0;
        if (CFG_VISION_ROUTE_ENABLE != 0 && Route_Src_Val == 0) {
            uint8_t digit = Vision_TakeDigit();
            if (digit >= 1U && digit <= 3U && Task_SetRoute(digit) == 0) {
                Route_Src_Val = 1;      /* 1 = 已按号码牌选路 */
                choose_way = (int)digit;
            } else if (Task_GetPhase() != TASK_PHASE_ROUTE_SELECT) {
                Route_Src_Val = 2;      /* 2 = 已过选路口，只能按回退路线 */
            } else if ((HAL_GetTick() - s_route_t0) >= CFG_ROUTE_WAIT_MS) {
                Route_Src_Val = 2;      /* 2 = 等号码牌超时，按回退路线 */
            } else {
                route_wait = 1U;        /* 号码牌未到：原地等，不发车 */
            }
        }
        light_hold = Light_Gate(vis);
        Task_SetHold(light_hold | route_wait);
        Light_Hold_Val = (int)light_hold;

        target = Task_Update(CFG_CTRL_DT,
                             Gray_Map(Gray_Choice_Val),
                             Gray_Weight_Val,
                             circle_pat);
    } else if (rc_mode == RC_MODE_MANUAL && rc.alive != 0u) {
        Task_SetHold(0U);
        Light_Hold_Val = 0;
        target.vx = (float)rc.vx * CFG_RC_VX_MAX / (float)CFG_RC_STICK_MAX;
        target.vy = (float)rc.vy * CFG_RC_VY_MAX / (float)CFG_RC_STICK_MAX;
        target.wz = (float)rc.w  * CFG_RC_WZ_MAX / (float)CFG_RC_STICK_MAX;
    } else {
        Task_SetHold(0U);
#if CFG_VISION_DEBUG
        /* 台架：绿灯慢速前进，红/黄/灭停 */
        if (vis.color == VISION_COLOR_GREEN) {
            target.vx = CFG_VISION_DEBUG_VX;
            Light_Hold_Val = 0;
        } else {
            Light_Hold_Val = (vis.color == VISION_COLOR_NONE) ? 0 : 1;
        }
#else
        Light_Hold_Val = 0;
#endif
    }
    s_prev_rc_mode = rc_mode;

    Task_State_Val = (int)Task_GetState();
    Task_Phase_Val = (int)Task_GetPhase();
    Route_Val = (int)Task_GetRoute();
    Gray_Circle_State_Val = (int)Task_GetCircleState();
    BodyVel_t cmd;
    VelRamp_Update(&s_vel_ramp, &target, CFG_CTRL_DT, &cmd);
    Mecanum_InverseLimited(cmd.vx, cmd.vy, cmd.wz, CFG_WHEEL_MAX_RPM, wheel_rpm);

    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        BSP_MotorId_t mid = (BSP_MotorId_t)s_wheel_to_motor[i];
        float spd = LPF_Update(&s_speed_lpf[i], Motor_Speed[mid]);
        float out = PID_Calc(wheel_rpm[i], spd, CFG_CTRL_DT, i);

        if (wheel_rpm[i] > 0.0f && out < 0.0f) out = 0.0f;
        if (wheel_rpm[i] < 0.0f && out > 0.0f) out = 0.0f;

        Output[mid] = out;      /* 和 Motor_Speed[] 一样按电机号排，方便对照 */
        BSP_Motor_SetDuty(mid, out);
    }
}

void update_choose(int way) {
    choose_way = way;
    s_mission_cfg.route = (uint8_t)way;
    Task_MissionConfig(&s_mission_cfg);
}

