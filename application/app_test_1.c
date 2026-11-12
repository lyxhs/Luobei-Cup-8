//
// Created by 刘宇翔 on 2026/11/12.
//

#include "app_test_1.h"
#include "main.h"
#include "bsp_motor.h"

void Motor_Init(void) {
    BSP_Motor_Init();
}

void Motor_Test(void) {
    BSP_Motor_SetDuty(1,0.5f);
}