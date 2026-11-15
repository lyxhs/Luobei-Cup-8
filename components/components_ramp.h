//
// Created by KoiAppler on 2026/11/14.
// 目标值斜坡，即速率限制器
//
// 解决什么问题：
//   上层给的目标是"阶跃"（0 -> 0.5m/s 瞬间），但底盘物理上有极限：
//     - 轮子急加速会打滑，麦轮打滑后里程计/闭环全部失真
//     - 电流冲击大，电池电压瞬间跌落，其它外设可能复位
//     - 急停/急转会让车体姿态突变，云台/发射机构受影响
//   斜坡把阶跃变成"按给定斜率爬升"，稳态值不变，只改动态过程。
//
// 两个层次：
//   Ramp_t     单值斜坡 —— 单个轮子的目标转速、舵机角度等
//   VelRamp_t  车体速度斜坡 —— 同时限制"线加速度"和"角加速度"，
//                              输出可直接用于麦轮运动逆解算
//
// 数学本质：一阶速率限制器，等效于"最大加速度约束"
//   out[k] = out[k-1] + clamp(target - out[k-1], -rate*dt, +rate*dt)
//   与低通的差别：斜坡不会滞后于稳态值（最终一定精确到达目标），
//   低通永远有一点稳态误差的"追赶"，两者常串联使用（先斜坡后低通）。
//

#ifndef COMPONENTS_RAMP_H
#define COMPONENTS_RAMP_H

/* 车体速度类型 ChassisVel_t：
 *   优先使用 components_chassis.h（麦轮运动学模块）里的定义；
 *   如果该模块还没同步到本地/仓库，下面用一份等价定义兜底，
 *   保证本文件的斜坡功能可以独立编译、独立使用。
 *   两份定义字段完全一致（vx / vy / wz 三个 float），内存布局相同、
 *   ABI 兼容，将来 chassis 模块入库后无需改动调用方代码。
 *   （等 chassis 正式提交后，这段 fallback 自然失效，可以删掉。） */
#if defined(__has_include)
#  if __has_include("components_chassis.h")
#    include "components_chassis.h"
#    define RAMP_HAVE_CHASSIS_TYPES 1
#  endif
#endif

#ifndef RAMP_HAVE_CHASSIS_TYPES
typedef struct {
    float vx;   /* m/s，向前为正 */
    float vy;   /* m/s，向左为正 */
    float wz;   /* rad/s，逆时针为正 */
} ChassisVel_t;
#endif

/* ---- 单值斜坡 ---- */
typedef struct {
    float value;      /* 当前输出值（内部状态） */
    float rate_up;    /* 上升斜率，单位/秒（如 rpm/s 或 m/s²） */
    float rate_down;  /* 下降斜率，单位/秒；通常可设得比上升大（减速更快） */
} Ramp_t;

/**
 * @brief 初始化单值斜坡
 * @param rate_up   上升斜率 >0
 * @param rate_down 下降斜率 >0（取 0 表示与上升相同）
 * @param init_value 初始输出值（一般给当前实际值，避免上电瞬间从0跳到目标）
 */
void  Ramp_Init(Ramp_t *r, float rate_up, float rate_down, float init_value);

/**
 * @brief 更新一拍
 * @param target 目标值
 * @param dt     距上次调用的时间，秒
 * @return 受限后的输出
 */
float Ramp_Update(Ramp_t *r, float target, float dt);

/** @brief 直接设定当前值（急停/模式切换时把状态同步到实际值，防止斜坡按旧值） */
void  Ramp_Reset(Ramp_t *r, float value);

/* ---- 车体速度斜坡 ---- */
typedef struct {
    float acc_lin;    /* 线加速度限制，太大会打滑 m/s² */
    float acc_ang;    /* 角加速度限制，太大原地转会甩尾/翻车 rad/s² */
    ChassisVel_t v;   /* 当前输出速度 */
} VelRamp_t;

/**
 * @brief 初始化车体速度斜坡
 * @param acc_lin 线加速度上限 m/s²
 * @param acc_ang 角加速度上限 rad/s²
 * 初始输出为 0（车静止）。
 */
void  VelRamp_Init(VelRamp_t *r, float acc_lin, float acc_ang);

/**
 * @brief 更新一拍
 * @param target 目标车体速度（vx前、vy左、wz逆时针）
 * @param dt     时间间隔，秒
 * @param out    输出受限后的车体速度（内部先读入 target，因此 out 与 target
 *               传同一变量也安全，如 VelRamp_Update(&r, &cmd, dt, &cmd)）
 */
void  VelRamp_Update(VelRamp_t *r, const ChassisVel_t *target, float dt, ChassisVel_t *out);

/** @brief 把当前输出同步到给定速度（急停用：VelRamp_Reset(&r, 0)） */
void  VelRamp_Reset(VelRamp_t *r, const ChassisVel_t *v);

#endif //COMPONENTS_RAMP_H
