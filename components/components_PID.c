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

/**
 * @brief 初始化PID控制器
 * @param integral_max 积分项对输出的最大贡献（绝对值）。因为 integral 里已含 Ki，
 *                     它直接叠加到输出上，所以取 output_max 量级（如 0.8~1.0），
 *                     不能取 output_max/Ki —— 那会让积分几乎没有上限
 * @param output_max   输出限幅（绝对值），对接 BSP_Motor_SetDuty 时取 1.0f
 * @param id 电机id
 */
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

/**
 * @brief 复位内部状态（参数保留）
 * 换目标/电机重新上电/控制模式切换时调用，防止旧积分和旧微分残留在
 * 新一轮控制里输出一个莫名的大值（TASK6 里目标切换瞬间突跳的同款问题）
 */
void PID_Reset(int id)
{
    Motor_PID[id].integral     = 0.0f;
    Motor_PID[id].last_err     = 0.0f;
    Motor_PID[id].last_measure = 0.0f;
    Motor_PID[id].out          = 0.0f;
}

/**
 * @brief 一次PID计算
 * @param target  目标值（轮速环：目标rpm）
 * @param measure 测量值（轮速环：编码器实测rpm）
 * @param dt      距上次调用的间隔，单位秒，必须 > 0
 * @return 限幅后的控制量（轮速环：duty，-1.0 ~ +1.0）
 */
float PID_Calc(float target, float measure, float dt,int id)
{
    /* ---- 误差量记录，用于后续响应 ---- */
    float err = target - measure;

    /* ---- P为比例项，误差的主响应 ---- */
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
    /* 积分项自身限幅：兜底，即使抗饱和逻辑没拦住（如Ki配比不当）也不会爆 */
    if (Motor_PID[id].integral >  Motor_PID[id].integral_max) Motor_PID[id].integral =  Motor_PID[id].integral_max;
    if (Motor_PID[id].integral < -Motor_PID[id].integral_max) Motor_PID[id].integral = -Motor_PID[id].integral_max;

    /* ---- 合成 + 输出限幅 ---- */
    float out = p + Motor_PID[id].integral + d;
    if (out >  Motor_PID[id].output_max) out =  Motor_PID[id].output_max;
    if (out < -Motor_PID[id].output_max) out = -Motor_PID[id].output_max;
    Motor_PID[id].out = out;   // 保存供外部观测,可以用CubeMonitor可视化监测或是调试打印

    return out;
}
