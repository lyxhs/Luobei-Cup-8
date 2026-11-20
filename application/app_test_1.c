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

volatile float Motor_Speed[MECANUM_WHEEL_COUNT];
float wheel_rpm[MECANUM_WHEEL_COUNT];
volatile float Output[4];
volatile int time = 0;
volatile float x[4] = {0.5f,0,-0.5f,0};
volatile float y[4] = {0,0.5f,0,-0.5f};
volatile int now = 0;

void Motor_Get_Speed(int id) {
    Motor_Speed[id] = BSP_Motor_GetSpeedRpm(id);
}

void Mecanum(float x,float y,float turn) {
    Mecanum_Inverse(x,y,turn,wheel_rpm);
}

void PID_test(void) {
    BSP_Motor_Update();
    for (int i = 0; i < 4; i++) {
        Motor_Get_Speed(i);
    }
    Mecanum(x[now%4],y[now%4],0);
    for (int i = 0; i < 4; i++) {
        float out = PID_Calc(wheel_rpm[i],Motor_Speed[i],0.01f,i);

        if (wheel_rpm[i] > 0.0f && out < 0.0f) out = 0.0f;
        if (wheel_rpm[i] < 0.0f && out > 0.0f) out = 0.0f;

        Output[i] = out;
        BSP_Motor_SetDuty(i, out);
    }
}


void Motor_Init(void) {
    BSP_Motor_Init();
    for (int i =0;i<4;i++) {
        float kp = (i == 0 || i == 1) ? CFG_PID_KP_LEFT : CFG_PID_KP_RIGHT;
        float ki = (i == 0 || i == 1) ? CFG_PID_KI_LEFT : CFG_PID_KI_RIGHT;
        BSP_Motor_SetDriveInvert(i, ((CFG_DRIVE_INVERT_MASK >> i) & 1U) != 0U);
        BSP_Motor_SetEncoderInvert(i, ((CFG_ENC_INVERT_MASK >> i) & 1U) != 0U);
        PID_Init(kp, ki, CFG_PID_KD, CFG_PID_INTEGRAL_MAX, CFG_PID_OUTPUT_MAX, i);
    }
    Mecanum_Init(0.026f,0.0575f,0.09f);
}



void Motor_Test(void) {
    time++;
    if (time>100) {
        now++;
        time = 0;
        Motor_Init();
    }
    PID_test();
}