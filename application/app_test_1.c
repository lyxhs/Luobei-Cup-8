//
// Created by 刘宇翔 on 2026/11/12.
//

#include "app_test_1.h"
#include "main.h"
#include "bsp_motor.h"
#include "components_PID.h"
#include "app_config.h"   /* 全车参数唯一来源，不要在这里写死数值 */

volatile float Motor_Speed = 0.0f;
volatile float Motor_Target = 150.0f;
volatile float Output = 0.0f;

void Motor_Get_Speed(void) {
    Motor_Speed = BSP_Motor_GetSpeedRpm(BSP_MOTOR_1);
}

void PID_test(void) {
    BSP_Motor_Update();
    Motor_Get_Speed();
    Output = PID_Calc(Motor_Target, Motor_Speed, CFG_CTRL_DT, BSP_MOTOR_1);
    BSP_Motor_SetDuty(BSP_MOTOR_1, Output);
}

void Motor_Init(void) {
    BSP_Motor_Init();
    BSP_Motor_SetEncoderInvert(BSP_MOTOR_1, true);
    PID_Init(CFG_PID_KP, CFG_PID_KI, CFG_PID_KD,
             CFG_PID_INTEGRAL_MAX, CFG_PID_OUTPUT_MAX, BSP_MOTOR_1);
}



void Motor_Test(void) {
    PID_test();
    BSP_Motor_Update();
}