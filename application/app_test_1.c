//
// Created by 刘宇翔 on 2026/11/12.
//

#include "app_test_1.h"
#include "main.h"
#include "bsp_motor.h"
#include "components_PID.h"
#include "app_config.h"
#include "components_mecanum.h"
#include "components_Tracking_PID.h"
#include "bsp_Grayscale.h"
#include "bsp_vision_uart.h"
#include "components_ramp.h"      /* 目标速度限加速度（防起步打滑） */
#include "components_filter.h"    /* 转速反馈低通（Kd 非 0 的前提） */

volatile float Motor_Speed[MECANUM_WHEEL_COUNT];
float wheel_rpm[MECANUM_WHEEL_COUNT];
volatile float Output = 0.0f;
volatile int time = 0;

/* ---- 视觉数据观测口（任务状态机待比赛任务明确后在此展开）----
 * Vision_GetColor/GetDigit 返回的是"最后一次收到的值"，没有时间戳，
 * 可能是旧数据；做任务切换判断时要自行加防抖和超时。 */
volatile uint8_t Vision_Color = 0xFF;  /* 0x01红 0x02黄 0x03绿 0x00灭 0xFF未收到 */
volatile uint8_t Vision_Digit = 0;     /* 1~9，0=未识别 */

/* ---- 算法模块实例（components 层：参数全来自 app_config.h）---- */
static VelRamp_t s_vel_ramp;                       /* 车体目标速度斜坡 */
static LPF_t     s_speed_lpf[MECANUM_WHEEL_COUNT]; /* 每轮转速反馈低通 */

void Motor_Get_Speed(int id) {
    Motor_Speed[id] = BSP_Motor_GetSpeedRpm(id);
}

void PID_test(void) {
    BSP_Motor_Update();
    for (int i = 0; i < 4; i++) {
        Motor_Get_Speed(i);
    }

    /* 灰度循迹：直线时用加权误差算横向修正 vy */
    float y = 0;
    if (BSP_Gray_Choice() == Gray_Straight) {
        float w = BSP_Gray_Weight(Gray_Straight);
        y = Tracking_PID_Calc(0, w, CFG_CTRL_DT);
    }

    /* 视觉结果：先读出挂全局变量供调试/上位机观察 */
    Vision_Color = Vision_GetColor();
    Vision_Digit = Vision_GetDigit();

    /* 控制链路：目标速度 → 斜坡限加速度 → 麦轮逆解（带限幅） → 轮速PID
     *   vx=0.5m/s 沿用原测试值；vy=循迹修正；wz=0（自转任务未开放） */
    BodyVel_t target = { 0.5f, y, 0.0f };
    BodyVel_t cmd;
    VelRamp_Update(&s_vel_ramp, &target, CFG_CTRL_DT, &cmd);
    Mecanum_InverseLimited(cmd.vx, cmd.vy, cmd.wz, CFG_WHEEL_MAX_RPM, wheel_rpm);

    for (int i = 0; i < 4; i++) {
        /* 反馈先过低通再进 PID：Kd=0.0005 已启用，裸反馈会让 D 项放大噪声 */
        float tgt = wheel_rpm[i];
        float spd = LPF_Update(&s_speed_lpf[i], Motor_Speed[i]);
        /* 方向校准（app_config.h 第7节）：装反/镜像安装的轮子，把目标与反馈
         * 一起取反——闭环仍然是负反馈，只是这一轮"它的正方向"对调了。
         * 注意：若只是接线极性反（电机转反、编码器也反），优先用
         * BSP_Motor_SetEncoderInvert() 校编码器方向，别动这里。 */
        if (CFG_INVERT_MASK & (1u << i)) {
            tgt = -tgt;
            spd = -spd;
        }
        Output = PID_Calc(tgt, spd, CFG_CTRL_DT, i);
        BSP_Motor_SetDuty(i, Output);
    }
}

void Motor_Init(void) {
    BSP_Motor_Init();
    BSP_Gray_Init();
    for (int i = 0; i < 4; i++) {
        PID_Init(CFG_PID_KP, CFG_PID_KI, CFG_PID_KD,
                 CFG_PID_INTEGRAL_MAX, CFG_PID_OUTPUT_MAX, i);
        LPF_Init(&s_speed_lpf[i], CFG_SPEED_LPF_HZ, CFG_CTRL_HZ);
    }
    Mecanum_Init(0.026f, 0.065f, 0.085f);  /* TODO: half_track 与图纸 222.5mm(半距0.1113)不符，量实车后统一到 CFG_HALF_* */
    Tracking_PID_Init(0.08f, 0.01f);
    VelRamp_Init(&s_vel_ramp, CFG_ACC_LINEAR, CFG_ACC_ANGULAR);
    VisionUart_Init();
}

void Motor_Test(void) {
    PID_test();
    BSP_Motor_Update();
}
