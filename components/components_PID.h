//
// Created by KoiAppler on 2026/11/13.
// 位置式PID（components算法层，禁止出现任何HAL调用，dt由调用方传入）
//

#ifndef COMPONENTS_PID_H
#define COMPONENTS_PID_H

typedef struct {
    // 参数（调试时可改）
    float kp, ki, kd;
    float integral_max;   // 积分项对输出的最大贡献（≈output_max，不是output_max/Ki）
    float output_max;     // 输出限幅（绝对值）
    // 状态（PID_Reset清零）
    float integral;
    float last_err;
    float last_measure;   // 微分先行用
    float out;            // 上次输出，外部可观测
} PID_t;

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float integral_max, float output_max);
float PID_Calc(PID_t *pid, float target, float measure, float dt);
void  PID_Reset(PID_t *pid);

#endif //COMPONENTS_PID_H
