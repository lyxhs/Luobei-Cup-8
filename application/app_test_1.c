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
volatile float Output = 0.0f;
volatile int time = 0;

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
    float y = 0;
    if (BSP_Gray_Choice() == Gray_Straight) {
        float w = BSP_Gray_Weight(Gray_Straight);
        y =Tracking_PID_Calc(0,w,0.01f);
    }
    Mecanum(0.5f,y,0);
    for (int i = 0; i < 4; i++) {
        Output = PID_Calc(wheel_rpm[i],Motor_Speed[i],0.01f,i);
        BSP_Motor_SetDuty(i, Output);
    }
}

void Motor_Init(void) {
    BSP_Motor_Init();
    BSP_Gray_Init();
    for (int i =0;i<4;i++) {
        PID_Init(CFG_PID_KP, CFG_PID_KI, CFG_PID_KD,CFG_PID_INTEGRAL_MAX, CFG_PID_OUTPUT_MAX, i);
    }
    Mecanum_Init(0.026f,0.065f,0.085f);
    Tracking_PID_Init(0.08f,0.01f);
}



void Motor_Test(void) {
    PID_test();
    BSP_Motor_Update();
}