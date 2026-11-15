//
// Created by KoiAppler on 2026/11/14.
// 目标值斜坡实现。核心是一个"每拍最多变化 step"的逼近器。
//

#include "components_ramp.h"

/**
 * @brief 通用逼近：让 cur 以不超过 step 的幅度靠近 target
 * 分三种情况：需要上升(正)、需要下降(负)、已到位。注意不能用 abs()，
 * 因为 step 可能为 0（参数非法时），要保证不会除零或来回抖动。
 */
static inline float approach(float cur, float target, float step)
{
    float diff = target - cur;
    if (diff > step)  return cur + step;
    if (diff < -step) return cur - step;
    return target;              // 已进入一步之内：直接到位，避免无限逼近留尾
}

/* ---- 单值斜坡 ---- */

void Ramp_Init(Ramp_t *r, float rate_up, float rate_down, float init_value)
{
    if (r == 0) return;
    r->rate_up   = (rate_up   > 0.0f) ? rate_up   : 0.0f;
    r->rate_down = (rate_down > 0.0f) ? rate_down : r->rate_up;
    r->value     = init_value;
}

float Ramp_Update(Ramp_t *r, float target, float dt)
{
    if (r == 0) return target;
    if (dt <= 0.0f) return r->value;    // 非法dt：不动作，避免除零/跳跃

    /* 上坡用 rate_up，下坡用 rate_down（减速通常允许更快） */
    float rate = (target > r->value) ? r->rate_up : r->rate_down;
    float step = rate * dt;

    r->value = approach(r->value, target, step);
    return r->value;
}

void Ramp_Reset(Ramp_t *r, float value)
{
    if (r == 0) return;
    r->value = value;
}

/* ---- 车体速度斜坡 ---- */

void VelRamp_Init(VelRamp_t *r, float acc_lin, float acc_ang)
{
    if (r == 0) return;
    r->acc_lin = (acc_lin > 0.0f) ? acc_lin : 0.0f;
    r->acc_ang = (acc_ang > 0.0f) ? acc_ang : 0.0f;
    r->v.vx = 0.0f;
    r->v.vy = 0.0f;
    r->v.wz = 0.0f;
}

void VelRamp_Update(VelRamp_t *r, const ChassisVel_t *target, float dt, ChassisVel_t *out)
{ 
    if (r == 0 || target == 0 || out == 0) return;
    if (dt <= 0.0f)
    {
        *out = r->v;
        return;
    }

    /* 先把目标三个分量读到局部变量：这样 out 和 target 传同一个变量也安全 */
    float tx = target->vx;
    float ty = target->vy;
    float tw = target->wz;

    float step_lin = r->acc_lin * dt;
    float step_ang = r->acc_ang * dt;

    r->v.vx = approach(r->v.vx, tx, step_lin);
    r->v.vy = approach(r->v.vy, ty, step_lin);
    r->v.wz = approach(r->v.wz, tw, step_ang);

    *out = r->v;
}

void VelRamp_Reset(VelRamp_t *r, const ChassisVel_t *v)
{
    if (r == 0) return;
    if (v == 0)
    {
        r->v.vx = 0.0f; r->v.vy = 0.0f; r->v.wz = 0.0f;
    }
    else
    {
        r->v = *v;
    }
}
