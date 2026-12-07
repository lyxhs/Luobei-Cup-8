/**
  ******************************************************************************
  * @file    components_mecanum.h
  * @brief   四轮麦克纳姆轮运动学解算（算法层，零 HAL 依赖）
  * @details
  *   坐标约定：
  *     x 轴：车头向前为正
  *     y 轴：车体向左为正
  *     omega：俯视逆时针（左转）为正，单位 rad/s
  *
  *   轮速数组下标是"物理轮位"，不是电机编号：
  *     [0] FL 左前   [1] RL 左后   [2] FR 右前   [3] RR 右后
  *   具体轮位接的是几号电机由 app_config.h 的 CFG_MAP_* 决定，应用层负责映射。
  *
  *   轮速单位：rpm（减速箱输出轴），正值表示该轮驱动车体向前。
  *   几何单位：m。
  *
  *   只提供"车体速度 -> 四轮转速"的逆解，限幅版本已经包含在内。
  *   若实测平移方向与预期相反，在调用处把 vy 取反即可，不要同时改动 vx / omega。
  ******************************************************************************
  */

#ifndef COMPONENTS_MECANUM_H
#define COMPONENTS_MECANUM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

#define MECANUM_WHEEL_COUNT     (4)

/**
  * @brief 轮速数组下标 = 物理轮位（不是 BSP 电机号，映射见 CFG_MAP_*）。
  */
typedef enum
{
    MECANUM_WHEEL_FL = 0,   /**< 左前轮 */
    MECANUM_WHEEL_RL = 1,   /**< 左后轮 */
    MECANUM_WHEEL_FR = 2,   /**< 右前轮 */
    MECANUM_WHEEL_RR = 3    /**< 右后轮 */
} Mecanum_WheelId_t;

/**
  * @brief 车体几何参数，单位均为 m。
  */
typedef struct
{
    float wheel_radius_m;       /**< 轮子半径（65 mm 轮子填 0.0325） */
    float half_wheelbase_m;     /**< 车体中心到前/后轴的距离（轴距的一半） */
    float half_track_m;         /**< 车体中心到左/右轮中心的距离（轮距的一半） */
} Mecanum_Geometry_t;


bool Mecanum_Init(float wheel_radius_m, float half_wheelbase_m, float half_track_m);


bool Mecanum_InverseLimited(float vx, float vy, float omega, float max_rpm,
                            float wheel_rpm[MECANUM_WHEEL_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* COMPONENTS_MECANUM_H */