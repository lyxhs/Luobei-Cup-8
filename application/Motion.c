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
volatile uint32_t Vis_Bytes_Val = 0;    /* 累计收到的原始字节数（诊断：不涨=线上没数据） */
volatile uint32_t Vis_CrcErr_Val = 0;   /* 累计 CRC 错帧数（诊断） */
volatile uint32_t Vis_Irq_Val = 0;      /* 累计串口中断次数（诊断：不涨=线上没电平跳变） */
volatile uint32_t Vis_ErrMask_Val = 0;  /* PE/FE/NE/ORE 累计（诊断：非0=波特率或电平不对） */
volatile uint32_t Vis_Start_Val = 0;    /* 累计发给视觉的 start 帧数（诊断：不涨=TX 没接） */
volatile int Light_Hold_Val = 0;        /* 1 = 正在因红灯停车 */
volatile int Route_Src_Val = 0;         /* 0=等号码牌 1=按号码牌选路 2=超时按回退路线 */

/* 灰度观测口 */
volatile int Gray_Choice_Val = 0;      /* 1直 2右 3左 */
volatile int Gray_OnLine_Val = 0;      /* 1 = 中间探头压线（车正压在线中央） */
volatile int Gray_Bits_Val = 0;        /* 1 =压黑线 */
volatile float Gray_Weight_Val = 0.0f; /* 左偏为正/右偏为负 */
volatile int Task_State_Val = 0;       /* 状态机状态：0循迹 1左转 2右转 3超时停车 */
volatile uint32_t Gray_Turn_Count_Val = 0; /* 已完成的直角转弯次数 */
volatile int Gray_Circle_Pat_Val = 0;      /* 圆特征：0不是切点 1切点（右+中同时压黑） */
volatile int Gray_Circle_State_Val = 0;    /* 圆状态：0未武装 1已武装 2调试停车 3圈上 4已出圈 */
volatile int Circle_Cfg_Err = 0;           /* 1 = 圆参数注入失败（正常应为 0） */
volatile int Task_Phase_Val = 0;           /* 任务阶段：0选路 1沿横线 2圆 3出圈后 4通道 */
volatile int Task_Phase_Ms_Val = 0;        /* 当前阶段已持续毫秒，调圆/汇合点用 */
volatile int Light_Armed_Val = 0;          /* 1 = 红绿灯已解锁（进圆或出圈后） */
volatile int Mission_Cfg_Err = 0;          /* 1 = 路线参数注入失败（正常应为 0） */
volatile int Route_Val = 0;                /* 状态机里实际生效的路线号（0=未启用） */
volatile int Team_Side_Val = 0;            /* 场地方位：0红方 1蓝方 */

/* 换边后的点动反馈：红方点 1 下，蓝方点 2 下 */
static uint8_t  s_side_fb_left = 0;        /* 剩余脉冲数 */
static uint8_t  s_side_fb_on = 0;          /* 1 = 正在转，0 = 两下之间的停顿 */
static uint16_t s_side_fb_ms = 0;          /* 当前这一段的剩余毫秒 */
static uint8_t  s_side_fb_wheel = 0;       /* 轮位下标 MECANUM_WHEEL_*，不是电机号 */

/* 遥控观测口 */
volatile int Rc_Alive_Val = 0;             /* 1 = 300ms 内收到过 LoRa 有效帧 */
volatile int Rc_Mode_Val = 0;              /* 0待机 1自动 2手动 */
volatile uint32_t Rc_Frames_Val = 0;       /* 累计有效帧数（CRC通过） */
volatile uint32_t Rc_CrcErr_Val = 0;       /* 累计CRC错误帧数 */
volatile int Rc_Keys_Val = 0;              /* 遥控器按键掩码原值（诊断：按K8应变0x10） */
volatile int Side_Key_Cnt_Val = 0;         /* 换边真正触发的次数（诊断） */
volatile int Rc_Vx_Val = 0;                /* 摇杆原始 -1000~1000（诊断：回中应接近0） */
volatile int Rc_Vy_Val = 0;
volatile int Rc_W_Val = 0;
volatile int Rc_Arm_Val = 0;               /* 右摇杆上下原始 -1000~1000（遥控端第 4 轴） */

/* 舵机观测口 */
volatile int   Servo1_Spin_Dir_Val  = 0;
volatile int   Servo_Cmd_En_Val     = 0;       /* 1 = 手动模式下已收到有效回中帧 */
volatile int   Servo2_Cmd_En_Val    = 0;       /* 1 = 遥控在线且大臂已就绪 */
volatile int   Servo2_Feedback_P_Val = 0;     /* 大臂实测位置，0 为回读失败 */
volatile int   Servo2_Jog_Result_Val = 0;    /* 1 发出，-1 回读失败，-2 到限位，-3 发送失败，-4 上一步未动 */
volatile int   Servo2_Feedback_Delta_P_Val = 0;
volatile int   Servo1_Boot_Mode_Val = 0;       /* 0 未读到，1 位置模式，其他模式禁止底座动作 */
volatile int   Servo2_Boot_Mode_Val = 0;       /* 同上，控制大臂 */
volatile uint32_t Servo2_Boot_Ms_Val = 0;
volatile float Servo2_Cmd_Angle_Val = -1.0f;   /* 2 号：-1 表示尚未发送复位指令 */
volatile int   Servo3_Spin_Dir_Val  = 0;        /* 3 号：0=停，1=顺时针(K6)，-1=逆时针(K5) */
volatile int   Servo4_Spin_Dir_Val  = 0;        /* 4 号：0=停，1=顺时针(K3)，-1=逆时针(K4) */
volatile int Servo3_Boot_Mode_Val = 0;  /* 启动查询结果，0 表示未收到有效模式 */
volatile int Servo4_Boot_Mode_Val = 0;
volatile int Servo3_Sent_Dir_Val = 0;   /* 最近成功发出的方向，不代表实际转动 */
volatile int Servo4_Sent_Dir_Val = 0;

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
    .tan3_stop_ms     = CFG_CIRCLE_TAN3_DEBUG_STOP_MS,
    .enter_timeout_ms = CFG_CIRCLE_ENTER_TIMEOUT_MS,
    .enter_splits     = CFG_CIRCLE_ENTER_SPLITS,
    .exit_splits      = CFG_CIRCLE_EXIT_SPLITS,
    .exit_total_n     = CFG_CIRCLE_EXIT_TANGENT_N,
    .tan_min_gap_ms   = CFG_CIRCLE_TAN_MIN_GAP_MS,
    .exit_guard_ms    = CFG_CIRCLE_EXIT_GUARD_MS,
};

static TaskMissionCfg_t s_mission_cfg = {
    .route           = CFG_ROUTE_DEFAULT,
    .confirm_n       = CFG_ROUTE_CONFIRM_N,
    .finish_vx       = CFG_FINISH_VX,
    .route_start_guard_ms = CFG_ROUTE_START_GUARD_MS,
    .route3_first_tan_ms = CFG_ROUTE3_FIRST_TAN_MS,
    .route_run_guard_ms = CFG_ROUTE_RUN_GUARD_MS,
    .route_all_guard_ms = CFG_ROUTE_ALL_GUARD_MS,
};

void Motor_Get_Speed(int id) {
    Motor_Speed[id] = BSP_Motor_GetSpeedRpm(id);
}

static uint32_t servo_boot_start;


static void Servo2_TryHome(void) {
    Servo2_Boot_Mode_Val = Servo_TryBootAngle(CFG_SERVO2_ID,
                                              CFG_SERVO2_BOOT_ANGLE, CFG_SERVO2_MOVE_MS);
    if (Servo2_Boot_Mode_Val == 1) {
        Servo2_Cmd_Angle_Val = CFG_SERVO2_BOOT_ANGLE;
        Servo2_Boot_Ms_Val = HAL_GetTick() - servo_boot_start;
    }
}

static void Servo_Boot(void) {
    uint32_t start = HAL_GetTick();
    servo_boot_start = start;
    Servo_Init();
    Servo1_Boot_Mode_Val = Servo2_Boot_Mode_Val = 0;
    Servo2_Boot_Ms_Val = 0;
    uint32_t next_poll = CFG_SERVO_BOOT_DELAY_MS;
    while (next_poll < CFG_SERVO_BOOT_TIMEOUT_MS) {
        uint32_t elapsed = HAL_GetTick() - start;
        if (elapsed < next_poll) {
            HAL_Delay(next_poll - elapsed);
        }
        elapsed = HAL_GetTick() - start;
        if (elapsed >= CFG_SERVO_BOOT_TIMEOUT_MS) break;
        next_poll = elapsed + CFG_SERVO_BOOT_POLL_MS;

        if (Servo1_Boot_Mode_Val == 0) {
            Servo1_Boot_Mode_Val = Servo_ReadBootMode(CFG_SERVO_CTRL_ID);
        }
        if (Servo2_Boot_Mode_Val == 0 && HAL_GetTick() - start < CFG_SERVO_BOOT_TIMEOUT_MS) {
            Servo2_TryHome();
        }
        if (Servo1_Boot_Mode_Val != 0 && Servo2_Boot_Mode_Val != 0) break;
    }
    /* 只查模式，不给小臂和夹爪下发启动动作。 */
    Servo3_Boot_Mode_Val = Servo_ReadBootMode(CFG_SERVO3_ID);
    Servo4_Boot_Mode_Val = Servo_ReadBootMode(CFG_SERVO4_ID);
    /* 有的舵机在 3 秒自检窗口末尾才开始应答。 */
    if (Servo1_Boot_Mode_Val == 0) Servo1_Boot_Mode_Val = Servo_ReadBootMode(CFG_SERVO_CTRL_ID);
    if (Servo2_Boot_Mode_Val == 0) Servo2_TryHome();
    if (Servo1_Boot_Mode_Val != 0 && Servo1_Boot_Mode_Val != SERVO_SIGNED_SPIN_MODE &&
        Servo_SetMode(CFG_SERVO_CTRL_ID, SERVO_SIGNED_SPIN_MODE) == 0) {
        while (!Servo_IsIdle()) {
            Servo_Task();
            HAL_Delay(1);
        }
        Servo1_Boot_Mode_Val = Servo_ReadBootMode(CFG_SERVO_CTRL_ID);
    }
}

void Motor_Init(void) {
    BSP_Motor_Init();
    BSP_Gray_Init();
    Task_SetSide(CFG_TEAM_SIDE_DEFAULT);
    Team_Side_Val = (int)Task_GetSide();
    /* 权重表是为蓝方调的；红方镜像使用（位置对调，正负号不变） */
    BSP_Gray_SetWeightMirror((CFG_TEAM_SIDE_DEFAULT == 0) ? 1U : 0U);

    for (int i = 0; i < 4; i++) {
        BSP_Motor_SetDriveInvert(i, ((CFG_DRIVE_INVERT_MASK >> i) & 1U) != 0U);
        BSP_Motor_SetEncoderInvert(i, ((CFG_ENC_INVERT_MASK >> i) & 1U) != 0U);
        float kp = (i == 0 || i == 1) ? CFG_PID_KP_LEFT : CFG_PID_KP_RIGHT;
        float ki = (i == 0 || i == 1) ? CFG_PID_KI_LEFT : CFG_PID_KI_RIGHT;
        PID_Init(kp, ki, CFG_PID_KD, CFG_PID_INTEGRAL_MAX, CFG_PID_OUTPUT_MAX, i);
        LPF_Init(&s_speed_lpf[i], CFG_SPEED_LPF_HZ, CFG_CTRL_HZ);
    }

    /* 几何参数统一从 app_config.h 取，别再写死在这里。
    改 app_config.h 的 CFG_WHEEL_RADIUS / CFG_HALF_WHEELBASE / CFG_HALF_TRACK 即可。 */
    Mecanum_Init(CFG_WHEEL_RADIUS, CFG_HALF_WHEELBASE, CFG_HALF_TRACK);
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

    Servo_Boot();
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
    static uint32_t s_lost_since = 0;

    if (rc.alive != 0u) {
        s_lost_since = 0;
        return rc.mode_seen ? rc.mode : RC_MODE_MANUAL;
    }

    /* 失联：先 STANDBY 停 CFG_RC_LOST_STOP_MS，再回 AUTO。
     * 这样不带遥控器也能自动循迹（原来失联会永久 STANDBY，车永远不动）。 */
    if (s_lost_since == 0u) {
        s_lost_since = HAL_GetTick();
        if (s_lost_since == 0u) {
            s_lost_since = 1u;       /* 0 被当成"还没记录" */
        }
    }
    if ((HAL_GetTick() - s_lost_since) >= (uint32_t)CFG_RC_LOST_STOP_MS) {
        return RC_MODE_AUTO;
    }
    return RC_MODE_STANDBY;
}

/* 启动漏读时从关节当前位置接管，手动模式中不补发上电复位动作。 */
static void Servo_RecoverManual(uint8_t id, volatile int *mode, volatile float *target,
                                uint32_t *next_probe) {
    uint32_t now = HAL_GetTick();
    if (*mode == 1 || (int32_t)(now - *next_probe) < 0 || !Servo_IsIdle()) return;
    *next_probe = now + 300u;
    uint8_t reply = Servo_ReadBootMode(id);
    if (reply != 1) {
        *mode = reply;
        return;
    }
    uint16_t pos = Servo_ReadPositionSync(id);
    if (pos) {
        *target = (pos - 500) * 0.135f;
        *mode = 1;
    }
}


/* 大臂每步从实测位置重新起算，给上一条位置指令留出执行和稳定时间。 */
static void Servo2_Jog(int active, uint8_t lift_request) {
    static uint32_t next_step;
    static int last_pos;
    static uint8_t lifting;
    static float lift_goal;
    static uint32_t lift_deadline;
    if (active) lifting = 0u; /* 摇杆优先。 */
    if (lift_request && !active && !lifting && Servo2_Boot_Mode_Val == 1) {
        lifting = 1u;
        lift_deadline = HAL_GetTick() + 800u;
        last_pos = 0;
    }
    if (lifting) {
        RcLinkData_t rc = BSP_Rc_Get();
        if (!rc.alive || !rc.arm_fresh || !rc.stick_fresh ||
            Rc_EffectiveMode(rc) != RC_MODE_MANUAL ||
            (int32_t)(HAL_GetTick() - lift_deadline) >= 0) lifting = 0u;
    }
    if (!active && !lifting) {
        last_pos = 0;
        return;
    }
    if ((int32_t)(HAL_GetTick() - next_step) < 0 || !Servo_IsIdle()) return;
    next_step = HAL_GetTick() + CFG_SERVO2_JOG_MOVE_MS + CFG_SERVO2_JOG_SETTLE_MS;
    int pos = Servo_ReadPositionSync(CFG_SERVO2_ID);
    Servo2_Feedback_P_Val = pos;
    if (!pos) {
        lifting = 0u;
        Servo2_Jog_Result_Val = -1;
        return;
    }
    Servo2_Feedback_Delta_P_Val = last_pos ? pos - last_pos : 0;

    BSP_Rc_Task();
    RcLinkData_t latest = BSP_Rc_Get();
    if (!latest.arm_fresh || Rc_EffectiveMode(latest) != RC_MODE_MANUAL) {
        lifting = 0u;
        return;
    }
    int stick = -(int)latest.arm;
    int travel = stick > 0 ? stick : -stick;
    if (lifting && travel > CFG_SERVO2_STICK_DEAD) {
        lifting = 0u;
        return;
    }
    if (!lifting && travel <= CFG_SERVO2_STICK_DEAD) return;
    if (travel > CFG_RC_STICK_MAX) travel = CFG_RC_STICK_MAX;
    float fraction = (float)(travel - CFG_SERVO2_STICK_DEAD) /
                     (CFG_RC_STICK_MAX - CFG_SERVO2_STICK_DEAD);
    float step = 2.0f + (CFG_SERVO2_JOG_STEP_DEG - 2.0f) * fraction;
    float current = (pos - 500) * 0.135f;
    if (lifting == 1u) {
        lift_goal = Clampf(current + CFG_SERVO2_LIFT_DELTA_DEG,
                            CFG_SERVO2_ANGLE_MIN, CFG_SERVO2_ANGLE_MAX);
        lifting = 2u;
    }
    if (lifting) {
        stick = 1;
        step = Clampf(lift_goal - current, 0.0f, CFG_SERVO2_JOG_STEP_DEG);
        if (step < 0.3f) {
            lifting = 0u;
            return;
        }
    }
    float target = Clampf(current + (stick > 0 ? step : -step),
                          CFG_SERVO2_ANGLE_MIN, CFG_SERVO2_ANGLE_MAX);
    float delta = target - current;
    if ((stick > 0 && delta < 0.3f) || (stick < 0 && delta > -0.3f) ||
        delta > step + 0.15f || delta < -step - 0.15f) {
        lifting = 0u;
        Servo2_Jog_Result_Val = -2;
        return;
    }
    float target_change = target - Servo2_Cmd_Angle_Val;
    if (last_pos && pos - last_pos >= -2 && pos - last_pos <= 2 &&
        target_change > -0.3f && target_change < 0.3f) {
        lifting = 0u;
        Servo2_Jog_Result_Val = -4;
        return;
    }
    if (Servo_SendPositionAngleSync(CFG_SERVO2_ID, target, CFG_SERVO2_JOG_MOVE_MS) != 0) {
        lifting = 0u;
        Servo2_Jog_Result_Val = -3;
        return;
    }
    Servo2_Jog_Result_Val = 1;
    last_pos = pos;
    Servo2_Cmd_Angle_Val = target;
    next_step = HAL_GetTick() + CFG_SERVO2_JOG_MOVE_MS + CFG_SERVO2_JOG_SETTLE_MS;
}


static void Side_Switch(void) {
    uint8_t side = (Task_GetSide() == 0u) ? 1u : 0u;
    Task_SetSide(side);
    Team_Side_Val = (int)side;
    /* 权重表跟随方位：红方(0)镜像，蓝方(1)用原表 */
    BSP_Gray_SetWeightMirror((side == 0u) ? 1U : 0U);
    Side_Key_Cnt_Val++;

    /* 镜像变了，循迹状态机从选路阶段重来，并重新等号码牌 */
    choose_way = CFG_ROUTE_DEFAULT;
    s_mission_cfg.route = (uint8_t)choose_way;
    (void)Task_MissionConfig(&s_mission_cfg);
    Task_Init(CFG_LINE_VX, CFG_TURN_WZ, CFG_TURN_TIME_S, CFG_TURN_TIMEOUT_S);
    Route_Src_Val = 0;

    /* 反馈：红方点左前轮 1 下，蓝方点右前轮 2 下 */
    s_side_fb_wheel = (side == 0u) ? (uint8_t)MECANUM_WHEEL_FL : (uint8_t)MECANUM_WHEEL_FR;
    s_side_fb_left  = (side == 0u) ? 1u : 2u;
    s_side_fb_on    = 1u;
    s_side_fb_ms    = CFG_SIDE_FB_MS;
}

volatile int Rc_Translate_Val = 0;
static uint8_t s_translate_hint;

/* 手动长按切平移，双击抬臂；待机长按换边。 */
static uint8_t K8_Update(RcLinkData_t rc, uint8_t mode) {
    static uint32_t started_at, last_tap;
    static uint8_t ready, held, press_mode, tap_pending;
    uint32_t now = HAL_GetTick();
    if (mode != RC_MODE_MANUAL || !rc.alive) Rc_Translate_Val = 0;
    if (!rc.alive || !rc.keys_fresh || mode == RC_MODE_AUTO || (held && mode != press_mode)) {
        held = ready = tap_pending = 0u;
        return 0u;
    }
    if (mode != RC_MODE_MANUAL || (tap_pending && now - last_tap > CFG_K8_DOUBLE_MS)) {
        tap_pending = 0u;
    }
    uint8_t centered = rc.stick_fresh &&
                       rc.vx > -CFG_SIDE_STICK_TH && rc.vx < CFG_SIDE_STICK_TH &&
                       rc.w > -CFG_SIDE_STICK_TH && rc.w < CFG_SIDE_STICK_TH;
    if (!(rc.keys & CFG_SIDE_KEY)) {
        uint8_t short_press = held && mode == RC_MODE_MANUAL && centered &&
                              now - started_at < CFG_RC_TRANSLATE_HOLD_MS;
        ready = 1u;
        held = 0u;
        if (short_press) {
            if (tap_pending) {
                tap_pending = 0u;
                return 1u;
            }
            last_tap = now;
            tap_pending = 1u;
        }
        return 0u;
    }
    if (ready) {
        started_at = now;
        press_mode = mode;
        ready = 0u;
        held = 1u;
    }
    uint32_t threshold = mode == RC_MODE_MANUAL ? CFG_RC_TRANSLATE_HOLD_MS : CFG_SIDE_HOLD_MS;
    if (!held || now - started_at < threshold || !centered) return 0u;
    held = tap_pending = 0u;
    if (mode == RC_MODE_MANUAL) {
        Rc_Translate_Val ^= 1;
        s_translate_hint = Rc_Translate_Val ? 1u : 0u;
    } else {
        Side_Switch();
    }
    return 0u;
}

/* 右摇杆优先。平移提示依次向两个方向短转，松杆或断链时只刷新有限圈数指令。 */
static void Servo1_UpdateRotation(RcLinkData_t rc, uint8_t mode) {
    static uint8_t centered, stable_frames;
    static int candidate, stable_dir;
    static uint32_t hint_started, last_stick_frame;
    int travel = rc.vy < 0 ? -(int)rc.vy : rc.vy;
    int dir = 0;
    uint16_t speed = 0;
    uint32_t now = HAL_GetTick();
    uint8_t new_stick = rc.stick_frames != last_stick_frame;
    last_stick_frame = rc.stick_frames;
    if (!rc.alive || mode != RC_MODE_MANUAL) centered = 0u;
    if (!rc.stick_fresh || !rc.alive || mode != RC_MODE_MANUAL) {
        s_translate_hint = 0u;
        stable_frames = 0u;
        candidate = stable_dir = 0;
    } else if (travel <= CFG_SERVO1_STOP_DEAD) {
        centered = 1u;
        stable_frames = 0u;
        candidate = stable_dir = 0;
    } else if (centered && new_stick) {
        int input_dir = rc.vy > 0 ? 1 : -1;
        if (stable_dir != input_dir) {
            stable_dir = 0;
            if (travel < CFG_SERVO1_START_DEAD) {
                stable_frames = 0u;
                candidate = 0;
            } else {
                if (input_dir != candidate) {
                    candidate = input_dir;
                    stable_frames = 0u;
                }
                if (++stable_frames >= 2u) stable_dir = input_dir;
            }
        }
    }
    Servo_Cmd_En_Val = centered && rc.stick_fresh;

    if (Servo_Cmd_En_Val && travel > CFG_SERVO1_STOP_DEAD) {
        s_translate_hint = 0u;
        dir = stable_dir;
        if (travel > CFG_RC_STICK_MAX) travel = CFG_RC_STICK_MAX;
        speed = (uint16_t)(CFG_SERVO1_SPIN_MIN +
                 (travel - CFG_SERVO1_STOP_DEAD) * (CFG_SERVO1_SPIN_MAX - CFG_SERVO1_SPIN_MIN) /
                 (CFG_RC_STICK_MAX - CFG_SERVO1_STOP_DEAD));
        if (travel < CFG_SERVO1_START_DEAD) {
            speed = (uint16_t)(speed * (travel - CFG_SERVO1_STOP_DEAD) /
                     (CFG_SERVO1_START_DEAD - CFG_SERVO1_STOP_DEAD));
        }
    } else if (Servo_Cmd_En_Val && Rc_Translate_Val && s_translate_hint) {
        if (s_translate_hint == 2u && now - hint_started >= CFG_RC_TRANSLATE_FB_MS) {
            s_translate_hint = 3u;
        } else if (s_translate_hint == 4u && now - hint_started >= CFG_RC_TRANSLATE_FB_MS) {
            s_translate_hint = 0u;
        }
        if (s_translate_hint) {
            dir = s_translate_hint <= 2u ? 1 : -1;
            speed = CFG_SERVO1_SPIN_MIN;
        }
    } else {
        s_translate_hint = 0u;
    }

    Servo1_Spin_Dir_Val = Servo_UpdateKeySpin(CFG_SERVO_CTRL_ID, dir, speed,
                                             CFG_SERVO1_SPIN_TURNS, CFG_SERVO1_SPIN_RESEND_MS);
    if (Servo1_Spin_Dir_Val == dir &&
        (s_translate_hint == 1u || s_translate_hint == 3u)) {
        hint_started = HAL_GetTick();
        s_translate_hint++;
    }
}

static BodyVel_t Manual_Target(RcLinkData_t rc, uint8_t imu_valid) {
    static uint8_t yaw_locked;
    static float yaw_ref;
    float forward = (float)rc.vx / CFG_RC_STICK_MAX;
    float sideways = (float)rc.w / CFG_RC_STICK_MAX;
    if (!Rc_Translate_Val) {
        yaw_locked = 0u;
        return (BodyVel_t){forward * CFG_RC_VX_MAX, 0.0f, sideways * CFG_RC_WZ_MAX};
    }

    sideways = -sideways;
    float abs_forward = forward < 0.0f ? -forward : forward;
    float abs_sideways = sideways < 0.0f ? -sideways : sideways;
    if (abs_forward < 0.06f && abs_sideways < 0.06f) {
        yaw_locked = 0u;
        return (BodyVel_t){0};
    }
    /* 明显偏向单轴时滤掉串轴，保留明确的斜向操作。 */
    if (abs_forward < 0.33f * abs_sideways) forward = abs_forward = 0.0f;
    if (abs_sideways < 0.33f * abs_forward) sideways = abs_sideways = 0.0f;
    float combined = abs_forward + abs_sideways;
    float scale = CFG_RC_TRANSLATE_MAX / (combined > 1.0f ? combined : 1.0f);
    float yaw_rate = 0.0f;
    if (imu_valid) {
        if (!yaw_locked) yaw_ref = Imu_Angle_Val;
        yaw_locked = 1u;
        float correction = ((yaw_ref - Imu_Angle_Val) * CFG_RC_TRANSLATE_YAW_KP -
                            Imu_Gz_Val * CFG_RC_TRANSLATE_YAW_KD) * 0.017453293f;
        yaw_rate = Clampf(correction, -CFG_RC_TRANSLATE_YAW_MAX, CFG_RC_TRANSLATE_YAW_MAX);
    } else {
        yaw_locked = 0u;
    }
    return (BodyVel_t){forward * scale, sideways * scale, yaw_rate};
}

/* 改 ID 验证：按 K3/K4/K5/K6 分别让 ID 001/002/003/004 点动一次。 */
static void Servo_Key_Probe(RcLinkData_t rc) {
#if CFG_SERVO_KEY_PROBE
    static uint8_t s_prev = 0u;
    static float   s_angle[SERVO_ID_MAX];
    static const uint8_t s_key[SERVO_ID_MAX] = {
        CFG_SERVO_KEY_ID1, CFG_SERVO_KEY_ID2, CFG_SERVO_KEY_ID3, CFG_SERVO_KEY_ID4
    };
    uint8_t pressed = (uint8_t)(rc.keys & (uint8_t)(~s_prev));
    s_prev = rc.keys;
    if (rc.alive == 0u || pressed == 0u) return;
#if CFG_SERVO3_KEY_POSITION
    /* K5/K6 归 3 号舵机长按旋转，探针不响应这两个键 */
    pressed &= (uint8_t)~(uint8_t)(CFG_SERVO3_KEY_CW | CFG_SERVO3_KEY_CCW);
#endif
#if CFG_SERVO4_KEY_POSITION
    /* K3/K4 归 4 号舵机长按旋转，探针不响应这两个键 */
    pressed &= (uint8_t)~(uint8_t)(CFG_SERVO4_KEY_CW | CFG_SERVO4_KEY_CCW);
#endif

    for (uint8_t i = 0u; i < SERVO_ID_MAX; i++) {
        if ((pressed & s_key[i]) == 0u) continue;
        s_angle[i] = (s_angle[i] == CFG_SERVO_KEY_PROBE_A)
                     ? CFG_SERVO_KEY_PROBE_B : CFG_SERVO_KEY_PROBE_A;
        (void)Servo_SetAngle((uint8_t)(i + 1u), s_angle[i], CFG_SERVO_KEY_PROBE_MS);
    }
#else
    (void)rc;
#endif
}

static int Servo_KeyDirection(uint8_t keys, uint8_t cw, uint8_t ccw) {
    uint8_t pressed = keys & (cw | ccw);
    if (pressed == cw) return 1;
    if (pressed == ccw) return -1;
    return 0;   /* 松开或同时按下两个方向 */
}

#if CFG_SERVO3_KEY_POSITION || CFG_SERVO4_KEY_POSITION
typedef struct {
    uint8_t id, increase, decrease, repeat;
    uint16_t step, move_ms;
    volatile int *direction, *sent_dir, *boot_mode, *pos, *target, *result;
} ServoJogConfig;

typedef struct {
    uint32_t last_key_frame, last_move;
    uint8_t last_keys, armed, pending;
} ServoJogState;

#if CFG_SERVO3_KEY_POSITION
volatile int Servo3_Pos_Val, Servo3_Target_P, Servo3_Jog_Result;
static ServoJogState s_servo3_jog;
static const ServoJogConfig s_servo3_cfg = {
    CFG_SERVO3_ID, CFG_SERVO3_KEY_CW, CFG_SERVO3_KEY_CCW, 0,
    CFG_SERVO3_STEP_P, CFG_SERVO3_MOVE_MS,
    &Servo3_Spin_Dir_Val, &Servo3_Sent_Dir_Val, &Servo3_Boot_Mode_Val,
    &Servo3_Pos_Val, &Servo3_Target_P, &Servo3_Jog_Result
};
#endif
#if CFG_SERVO4_KEY_POSITION
volatile int Servo4_Pos_Val, Servo4_Target_P, Servo4_Jog_Result;
static ServoJogState s_servo4_jog;
static const ServoJogConfig s_servo4_cfg = {
    CFG_SERVO4_ID, CFG_SERVO4_KEY_CW, CFG_SERVO4_KEY_CCW, 1,
    CFG_SERVO4_STEP_P, CFG_SERVO4_MOVE_MS,
    &Servo4_Spin_Dir_Val, &Servo4_Sent_Dir_Val, &Servo4_Boot_Mode_Val,
    &Servo4_Pos_Val, &Servo4_Target_P, &Servo4_Jog_Result
};
#endif

static void Servo_UpdatePosition(const ServoJogConfig *cfg, ServoJogState *state,
                                 RcLinkData_t rc, uint8_t mode) {
    uint8_t new_keys = rc.key_frames != state->last_key_frame;
    state->last_key_frame = rc.key_frames;
    uint8_t keys = rc.keys & (cfg->increase | cfg->decrease);
    *cfg->direction = Servo_KeyDirection(keys, cfg->increase, cfg->decrease);

    if (!rc.alive || !rc.keys_fresh || mode != RC_MODE_MANUAL) {
        state->armed = rc.alive && rc.keys_fresh && !keys;
        state->pending = 0;
        state->last_keys = keys;
        *cfg->sent_dir = 0;
        return;
    }
    if (!keys) state->armed = 1u;
    if (new_keys) {
        uint8_t previous_keys = state->last_keys;
        state->last_keys = keys;
        if (keys && !*cfg->direction) state->armed = 0;
        if (!keys || !state->armed) state->pending = 0;
        else if (keys != previous_keys) state->pending = 1;
    }
    if (!keys && HAL_GetTick() - state->last_move >= cfg->move_ms + 50u) {
        *cfg->sent_dir = 0;
    }
    /* 按住时用尚未过期的键值继续步进，无需等待下一帧按键重发。 */
    int dir = *cfg->direction;
    if (!state->armed || !dir || (!cfg->repeat && !state->pending) || !Servo_IsIdle() ||
        (*cfg->sent_dir != 0 && HAL_GetTick() - state->last_move < cfg->move_ms + 50u)) return;

    state->pending = 0;
    if (*cfg->boot_mode == 0) *cfg->boot_mode = Servo_ReadBootMode(cfg->id);
    if (*cfg->boot_mode != 1) {
        *cfg->result = -1;
        state->armed = 0;
        return;
    }
    int pos = Servo_ReadPositionSync(cfg->id);
    *cfg->pos = pos;
    if (!pos || (dir == *cfg->sent_dir && *cfg->target &&
                 (pos < *cfg->target - 15 || pos > *cfg->target + 15))) {
        *cfg->result = -2;
        state->armed = 0;
        *cfg->sent_dir = 0;
        return;
    }
    int target = pos + dir * cfg->step;
    if (target < 500) target = 500;
    if (target > 2500) target = 2500;
    if (target == pos) {
        *cfg->result = -3;
        state->armed = 0;
        return;
    }
    /* 回读期间可能刚好松键、断链或切换模式。 */
    BSP_Rc_Task();
    RcLinkData_t latest = BSP_Rc_Get();
    if (Rc_EffectiveMode(latest) != RC_MODE_MANUAL || !latest.keys_fresh ||
        Servo_KeyDirection(latest.keys, cfg->increase, cfg->decrease) != dir) return;
    if (Servo_SetPos(cfg->id, (uint16_t)target, cfg->move_ms) != 0) {
        *cfg->result = -4;
        return;
    }
    *cfg->target = target;
    *cfg->sent_dir = dir;
    state->last_move = HAL_GetTick();
    *cfg->result = 1;
}
#endif

static uint8_t Light_Gate(VisionState_t vis) {
    /* 规则：看到红灯就停；其他一切情况（绿/黄/灭/视觉掉线）都正常行驶。
     * CFG_VISION_LIGHT_GLOBAL=1：全局认红，任何阶段都生效；
     * CFG_VISION_LIGHT_GLOBAL=0：仍要求 LightArmed（出圆之后）才认红，
     * 否则起点附近的红色启动区/道具会让车停在发车线。 */
    if (CFG_VISION_LIGHT_ENABLE == 0) {
        return 0;
    }
    if (vis.alive == 0u) {          /* 视觉掉线：收不到红灯，按正常行驶 */
        return 0;
    }
    if (CFG_VISION_LIGHT_GLOBAL == 0 && Task_GetLightArmed() == 0u) {
        return 0;                   /* 非全局模式：还没到红绿灯路段不认红 */
    }
    return (vis.color == VISION_COLOR_RED) ? 1u : 0u;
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
    Vision_Task();                    /* start 发送：CFG_VISION_START_ENABLE=0 时是空函数 */
    VisionState_t vis = Vision_Get();
    Vis_Color_Val = (int)vis.color;
    Vis_Digit_Val = (int)vis.digit;
    Vis_Alive_Val = (int)vis.alive;
    Vis_Frames_Val = vis.frames;
    Vis_Bytes_Val = Vision_GetByteCount();
    Vis_CrcErr_Val = Vision_GetCrcErrCount();
    Vis_Irq_Val = Vision_GetIrqCount();
    Vis_ErrMask_Val = Vision_GetErrMask();
    Vis_Start_Val = Vision_GetStartCount();


    Gray_Choice_Val = BSP_Gray_Choice();
    Gray_OnLine_Val = (Gray_Check[2] && !Gray_Check[0] && !Gray_Check[4]) ? 1 : 0;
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
    RcLinkData_t rc = BSP_Rc_Get();
    Servo_Task();
    Rc_Alive_Val = (int)rc.alive;
    Rc_Frames_Val = rc.frames;
    Rc_CrcErr_Val = rc.crc_err;
    Rc_Keys_Val = (int)rc.keys;
    Rc_Vx_Val = (int)rc.vx;
    Rc_Vy_Val = (int)rc.vy;
    Rc_W_Val  = (int)rc.w;
    Rc_Arm_Val = (int)rc.arm;
    uint8_t rc_mode = Rc_EffectiveMode(rc);
#if CFG_VISION_DEBUG
    rc_mode = RC_MODE_STANDBY;        /* 台架模式：不看遥控，只跟红绿灯 */
#endif
    Rc_Mode_Val = (int)rc_mode;
    uint8_t lift_request = K8_Update(rc, rc_mode);
    static uint8_t s_prev_rc_mode = RC_MODE_STANDBY;
    static uint32_t s_route_t0 = 0;

    Servo1_UpdateRotation(rc, rc_mode);
    static uint32_t next_arm_probe;

    /* 大臂在有效位置回读后才下发增量，暂时漏读在下一个控制周期重试。 */
    static uint8_t arm_wait_for_center = 0u;
    int arm_stick = rc.arm > CFG_SERVO2_STICK_DEAD || rc.arm < -CFG_SERVO2_STICK_DEAD;
    if (!rc.arm_fresh) arm_wait_for_center = 1u;
    else if (!arm_stick) arm_wait_for_center = 0u;
    if (rc_mode == RC_MODE_MANUAL && rc.arm_fresh) {
        Servo_RecoverManual(CFG_SERVO2_ID, &Servo2_Boot_Mode_Val,
                            &Servo2_Cmd_Angle_Val, &next_arm_probe);
    }
    Servo2_Cmd_En_Val = rc_mode == RC_MODE_MANUAL && rc.arm_fresh &&
                       Servo2_Boot_Mode_Val == 1 && !arm_wait_for_center;
    Servo2_Jog(Servo2_Cmd_En_Val && arm_stick, lift_request);
    Servo_Key_Probe(rc);
#if CFG_SERVO3_KEY_POSITION
    Servo_UpdatePosition(&s_servo3_cfg, &s_servo3_jog, rc, rc_mode);
#endif
#if CFG_SERVO4_KEY_POSITION
    Servo_UpdatePosition(&s_servo4_cfg, &s_servo4_jog, rc, rc_mode);
#endif

    BodyVel_t target = { 0.0f, 0.0f, 0.0f };
    uint8_t light_hold = 0;
    if (rc_mode == RC_MODE_AUTO) {
        /* s_route_t0 == 0 是"上电后第一次进 AUTO"：遥控器开机就报 AUTO 时，
         * s_prev_rc_mode 初值也是 AUTO，上面那个跳变条件永远不成立，
         * 等号码牌的 3 秒会从开机瞬间开始算 —— 车还没放好就超时回退了。
         * 所以首次进 AUTO 也要把计时起点定在"这一拍"。 */
        if (s_prev_rc_mode != RC_MODE_AUTO || s_route_t0 == 0u) {
            Task_Init(CFG_LINE_VX, CFG_TURN_WZ, CFG_TURN_TIME_S, CFG_TURN_TIMEOUT_S);
            s_route_t0 = HAL_GetTick();
            if (Route_Src_Val != 0) {
                Task_SetRoute((uint8_t)choose_way);   /* 路线已确定：直接沿用，不再等号码牌 */
            }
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
        target = Manual_Target(rc, imu.valid);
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

    /* 起转的那一拍，把 4 路速度环的积分 + 反馈滤波全清掉。
     * 上一拍还在 +62rpm（积分是正的），下一拍要求某两路 -78rpm，
     * 不清积分的话 PID 输出还是正的，会被下面的方向钳位卡在 0，
     * 反向那两路要等积分泄掉才出力 —— 表现就是"一边前进一边转"，
     * 转不到中心，而是绕着另一侧画弧。 */
    {
        static int s_prev_motion_state = 0;
        int st = (int)Task_GetState();
        int was_turn = (s_prev_motion_state == (int)TASK_TURN_LEFT ||
                        s_prev_motion_state == (int)TASK_TURN_RIGHT);
        int is_turn  = (st == (int)TASK_TURN_LEFT || st == (int)TASK_TURN_RIGHT);

        if (is_turn && !was_turn) {
            for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
                PID_Reset(i);
                LPF_Reset(&s_speed_lpf[i]);
            }
        }
        s_prev_motion_state = st;
    }
    Task_Phase_Val = (int)Task_GetPhase();
    Task_Phase_Ms_Val = (int)Task_GetPhaseMs();
    Light_Armed_Val = (int)Task_GetLightArmed();
    Route_Val = (int)Task_GetRoute();
    Gray_Circle_State_Val = (int)Task_GetCircleState();
    BodyVel_t cmd;
    VelRamp_Update(&s_vel_ramp, &target, CFG_CTRL_DT, &cmd);
    Mecanum_InverseLimited(cmd.vx, cmd.vy, cmd.wz * CFG_WZ_SIGN, CFG_WHEEL_MAX_RPM, wheel_rpm);

    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        BSP_MotorId_t mid = (BSP_MotorId_t)s_wheel_to_motor[i];
        float spd = LPF_Update(&s_speed_lpf[i], Motor_Speed[mid]);
        float out = PID_Calc(wheel_rpm[i], spd, CFG_CTRL_DT, i);

        if (wheel_rpm[i] > 0.0f && out < 0.0f) out = 0.0f;
        if (wheel_rpm[i] < 0.0f && out > 0.0f) out = 0.0f;

        Output[mid] = out;      /* 和 Motor_Speed[] 一样按电机号排，方便对照 */
        BSP_Motor_SetDuty(mid, out);
    }

    /* 换边点动反馈：待机时目标速度为零，这里直接覆盖占空比，不干扰循迹。
     * 用"点几下"编码方位：红方 1 下，蓝方 2 下，不必去分辨是哪个轮子在转。 */
    if (s_side_fb_on != 0u || s_side_fb_left > 0u) {
        if (s_side_fb_ms > CFG_CTRL_MS) {
            s_side_fb_ms = (uint16_t)(s_side_fb_ms - CFG_CTRL_MS);
        } else {
            s_side_fb_ms = 0;
            if (s_side_fb_on != 0u) {              /* 这一下转完 */
                s_side_fb_on = 0;
                if (s_side_fb_left > 0u) {
                    s_side_fb_left--;
                }
                if (s_side_fb_left > 0u) {
                    s_side_fb_ms = CFG_SIDE_FB_GAP_MS;
                }
            } else {                               /* 停顿结束，开始下一下 */
                s_side_fb_on = 1;
                s_side_fb_ms = CFG_SIDE_FB_MS;
            }
        }

        for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
            BSP_MotorId_t mid = (BSP_MotorId_t)s_wheel_to_motor[i];
            float out = ((i == (int)s_side_fb_wheel) && (s_side_fb_on != 0u)) ? CFG_SIDE_FB_DUTY : 0.0f;
            Output[mid] = out;
            BSP_Motor_SetDuty(mid, out);
        }

        if (s_side_fb_on == 0u && s_side_fb_left == 0u) {
            for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
                PID_Reset(i);   /* 点动期间转速反馈会进积分，结束清一次 */
            }
        }
    }
}

void update_choose(int way) {
    choose_way = way;
    s_mission_cfg.route = (uint8_t)way;
    Task_MissionConfig(&s_mission_cfg);
}

