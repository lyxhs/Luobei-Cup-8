//
// Created by KoiAppler on 2026/11/13.
// 位置式PID（components算法层，禁止出现任何HAL调用，dt由调用方传入）
//

#ifndef COMPONENTS_PID_H
#define COMPONENTS_PID_H

typedef struct {
    // 参数（调试时可改）
    float kp, ki, kd;
    float integral_max;
    float output_max;
    float integral;
    float last_err;
    float last_measure;
    float out;
} PID_t;



void PID_Init(float kp, float ki, float kd,float integral_max, float output_max,int id);
float PID_Calc(float target, float measure, float dt,int id);
void  PID_Reset(int id);

#endif //COMPONENTS_PID_H
