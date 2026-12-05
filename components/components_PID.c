//
// Created by KoiAppler on 2026/11/13.
// 位置式PID实现。
//一些设计：
//  1. 纯C、零HAL依赖 —— dt由调用方传入，方便脱离板子在PC上验证
//  2. 参数与状态同封装在 PID_t —— CubeMonitor 直接改 pid.kp 即时生效
//  3. 抗积分饱和：输出已顶格时停止累计积分（条件积分法）
//  4. 微分先行：对测量值求差分而非误差，目标突变时不会输出尖峰
//

#include <stdbool.h>
#include "components_PID.h"

static PID_t Motor_PID[4];

void PID_Init(float kp, float ki, float kd,
              float integral_max, float output_max,int id)
{
    Motor_PID[id].kp = kp;
    Motor_PID[id].ki = ki;
    Motor_PID[id].kd = kd;
    Motor_PID[id].integral_max = integral_max;
    Motor_PID[id].output_max   = output_max;
    PID_Reset(id);
}

void PID_Reset(int id)
{
    Motor_PID[id].integral     = 0.0f;
    Motor_PID[id].last_err     = 0.0f;
    Motor_PID[id].last_measure = 0.0f;
    Motor_PID[id].out          = 0.0f;
}

float PID_Calc(float target, float measure, float dt,int id)
{
    float err = target - measure;
    float p = Motor_PID[id].kp * err;
    float d = 0.0f;
    if (Motor_PID[id].kd != 0.0f && dt > 0.0f)
    {
        d = -Motor_PID[id].kd * (measure - Motor_PID[id].last_measure) / dt;
    }
    Motor_PID[id].last_measure = measure;
    Motor_PID[id].last_err     = err;
    float out_pre = p + Motor_PID[id].integral + d;
    bool  saturated = (out_pre >  Motor_PID[id].output_max && err > 0.0f) ||
                      (out_pre < -Motor_PID[id].output_max && err < 0.0f);
    if (!saturated && dt > 0.0f)
    {
        Motor_PID[id].integral += Motor_PID[id].ki * err * dt;
    }
    if (Motor_PID[id].integral >  Motor_PID[id].integral_max) Motor_PID[id].integral =  Motor_PID[id].integral_max;
    if (Motor_PID[id].integral < -Motor_PID[id].integral_max) Motor_PID[id].integral = -Motor_PID[id].integral_max;

    float out = p + Motor_PID[id].integral + d;
    if (out >  Motor_PID[id].output_max) out =  Motor_PID[id].output_max;
    if (out < -Motor_PID[id].output_max) out = -Motor_PID[id].output_max;
    Motor_PID[id].out = out;

    return out;
}
