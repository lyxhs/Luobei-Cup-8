//
// Created by 刘宇翔 on 2026/11/12.
//
// 2026-11-21 合并说明：本地(视觉观测+串口初始化) 与 远程1.5.1(四方向测试、
// 左右分参数、DRV/ENC取反宏、AT8236最小占比修正) 冲突，此版本为两边合并结果。
// 当前默认行为 = 队友的四方向自动测试；循迹/状态机链路待灰度标定后再切回。

#include "app_test_1.h"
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
volatile int time = 0;
/* 四方向自动测试序列：前进 -> 左移 -> 后退 -> 右移，每方向 1 秒（Motor_Test 轮换） */
volatile float x[4] = {0.5f,0,-0.5f,0};
volatile float y[4] = {0,0.5f,0,-0.5f};
volatile int now = 0;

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

/* ---- 算法模块实例（components 层：参数全来自 app_config.h）---- */
static VelRamp_t s_vel_ramp;                       /* 车体目标速度斜坡 */
static LPF_t     s_speed_lpf[MECANUM_WHEEL_COUNT]; /* 每轮转速反馈低通 */

void Motor_Get_Speed(int id) {
    Motor_Speed[id] = BSP_Motor_GetSpeedRpm(id);
}

/* 麦轮逆解便捷封装（队友 1.5.1）：直接给车体速度，轮目标 rpm 写入 wheel_rpm */
void Mecanum(float x,float y,float turn) {
    Mecanum_Inverse(x,y,turn,wheel_rpm);
}

void PID_test(void) {
    BSP_Motor_Update();
    for (int i = 0; i < 4; i++) {
        Motor_Get_Speed(i);
    }

    /* 视觉结果：只刷新观测口，不影响电机测试 */
    Vision_Color = Vision_GetColor();
    Vision_Digit = Vision_GetDigit();

    /* 四方向自动轮换测试（队友 1.5.1） */
    Mecanum(x[now%4],y[now%4],0);
    for (int i = 0; i < 4; i++) {
        float out = PID_Calc(wheel_rpm[i],Motor_Speed[i],CFG_CTRL_DT,i);

        /* 输出方向保护：目标为正时不输出负占空比（反之亦然），防止 D 项把输出打反 */
        if (wheel_rpm[i] > 0.0f && out < 0.0f) out = 0.0f;
        if (wheel_rpm[i] < 0.0f && out > 0.0f) out = 0.0f;

        Output[i] = out;
        BSP_Motor_SetDuty(i, out);
    }
}

void Motor_Init(void) {
    BSP_Motor_Init();
    BSP_Gray_Init();

    for (int i = 0; i < 4; i++) {
        /* 方向标定（app_config.h 第7节）：DRV=输出取反，ENC=编码器取反 */
        BSP_Motor_SetDriveInvert(i, ((CFG_DRIVE_INVERT_MASK >> i) & 1U) != 0U);
        BSP_Motor_SetEncoderInvert(i, ((CFG_ENC_INVERT_MASK >> i) & 1U) != 0U);
        /* 左/右电机个体差异大（右侧约2.4倍），增益分开配 */
        float kp = (i == 0 || i == 1) ? CFG_PID_KP_LEFT : CFG_PID_KP_RIGHT;
        float ki = (i == 0 || i == 1) ? CFG_PID_KI_LEFT : CFG_PID_KI_RIGHT;
        PID_Init(kp, ki, CFG_PID_KD, CFG_PID_INTEGRAL_MAX, CFG_PID_OUTPUT_MAX, i);
        LPF_Init(&s_speed_lpf[i], CFG_SPEED_LPF_HZ, CFG_CTRL_HZ);
    }

    Mecanum_Init(0.026f, 0.0575f, 0.09f);   /* 几何以实车实测为准 */
    Tracking_PID_Init(0.135f, 0.008f);        /* 切回循迹链路时直接可用 */
    Task_Init(CFG_LINE_VX, CFG_TURN_WZ, CFG_TURN_TIME_S, CFG_TURN_TIMEOUT_S);  /* 状态机参数注入 */
    VelRamp_Init(&s_vel_ramp, CFG_ACC_LINEAR, CFG_ACC_ANGULAR);
    VisionUart_Init();
}

void Motor_Test(void) {
    Task_test();
}

/* ==== 转向以及曲线循迹的状态机 ==== */
static TaskGrayState_t Gray_Map(int bsp_choice) {
    switch (bsp_choice) {
    case Gray_Straight:  return TaskGray_Straight;
    case Gray_TurnLeft:  return TaskGray_TurnLeft;
    case Gray_TurnRight: return TaskGray_TurnRight;
    default:             return TaskGray_Lost;
    }
}

void Task_test(void) {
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
    Gray_Weight_Val = BSP_Gray_Weight(Gray_Straight);
    BodyVel_t target = Task_Update(CFG_CTRL_DT,
                                   Gray_Map(Gray_Choice_Val),
                                   Gray_Weight_Val);
    Task_State_Val = (int)Task_GetState();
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
