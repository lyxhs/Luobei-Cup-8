//
// Created by 刘宇翔 on 2026/11/19.
//

#ifndef LUOBEI_CUP_8_COMPONENTS_TRACKING_PID_H
#define LUOBEI_CUP_8_COMPONENTS_TRACKING_PID_H

typedef struct {
    float kp,ki;
    float output_max;
    float integral_max;
    float integral;
}Tracking_PID;

extern int now_toward;

#endif //LUOBEI_CUP_8_COMPONENTS_TRACKING_PID_H


void Tracking_PID_Init(float kp,float ki);

float Tracking_PID_Calc(float Target,float measure,float dt);

/** @brief 清零积分（模式切换/转弯结束后调用，防止旧积分让 vy 突跳） */
void Tracking_PID_Reset(void);
