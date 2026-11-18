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
  *   轮速数组下标与 BSP_MotorId_t 的编号一致（按 PCB1 v1.0 的安装方式）：
  *     [0] M1 左前 FL
  *     [1] M2 左后 RL
  *     [2] M3 右前 FR
  *     [3] M4 右后 RR
  *
  *   轮速单位：rpm（减速箱输出轴），正值表示该轮驱动车体向前。
  *   几何单位：m。
  *
  *   逆解（车体速度 -> 四轮转速）：
  *     v_FL = vx - vy - K*omega
  *     v_FR = vx + vy + K*omega
  *     v_RR = vx - vy + K*omega
  *     v_RL = vx + vy - K*omega
  *   其中 K = half_wheelbase + half_track。
  *
  *   正解（四轮转速 -> 车体速度）：
  *     vx    = ( FL + FR + RR + RL) / 4
  *     vy    = (-FL + FR - RR + RL) / 4
  *     omega = (-FL + FR + RR - RL) / (4K)
  *
  *   以上公式对应标准 X 型安装。若实测平移方向与预期相反，
  *   在调用处把 vy 取反即可，不要同时改动 vx / omega。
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
  * @brief 轮速数组下标，与 BSP_MotorId_t 的 M1~M4 一一对应。
  */
typedef enum
{
    MECANUM_WHEEL_FL = 0,   /**< M1：左前 */
    MECANUM_WHEEL_RL = 1,   /**< M2：左后 */
    MECANUM_WHEEL_FR = 2,   /**< M3：右前 */
    MECANUM_WHEEL_RR = 3    /**< M4：右后 */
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

/**
  * @brief  初始化麦轮解算模块并设置几何参数。
  * @param  wheel_radius_m    轮子半径，m，必须 > 0
  * @param  half_wheelbase_m  轴距的一半，m，必须 >= 0
  * @param  half_track_m      轮距的一半，m，必须 >= 0
  * @retval true 参数合法并初始化成功；false 参数非法
  * @note   只需在应用层初始化时调用一次。几何参数不合法时模块保持未就绪，
  *         后续解算函数全部返回 false。
  */
bool Mecanum_Init(float wheel_radius_m, float half_wheelbase_m, float half_track_m);

/**
  * @brief  运行时修改几何参数（例如换轮子后重新标定）。
  * @param  wheel_radius_m    轮子半径，m
  * @param  half_wheelbase_m  轴距的一半，m
  * @param  half_track_m      轮距的一半，m
  * @retval true 成功；false 参数非法
  */
bool Mecanum_SetGeometry(float wheel_radius_m, float half_wheelbase_m, float half_track_m);

/**
  * @brief  读取当前几何参数。
  * @param  geometry 输出结构体指针，不能为 NULL
  * @retval true 成功；false 未初始化或指针为空
  */
bool Mecanum_GetGeometry(Mecanum_Geometry_t *geometry);

/**
  * @brief  查询模块是否已就绪。
  * @retval true 已初始化；false 未初始化
  */
bool Mecanum_IsReady(void);

/**
  * @brief  逆解：由车体速度计算四个轮子的目标转速。
  * @param  vx        前进速度，m/s
  * @param  vy        左移速度，m/s
  * @param  omega     自转角速度，rad/s，逆时针为正
  * @param  wheel_rpm 输出数组，长度 MECANUM_WHEEL_COUNT，单位 rpm
  * @retval true 成功；false 未初始化或指针为空
  * @note   不做转速限幅，超限请使用 Mecanum_InverseLimited()。
  */
bool Mecanum_Inverse(float vx, float vy, float omega,
                     float wheel_rpm[MECANUM_WHEEL_COUNT]);

/**
  * @brief  带限幅的逆解：任一轮超过 max_rpm 时，四个轮速等比缩小。
  * @param  vx        前进速度，m/s
  * @param  vy        左移速度，m/s
  * @param  omega     自转角速度，rad/s
  * @param  max_rpm   单轮允许的最大转速，rpm，必须 > 0
  * @param  wheel_rpm 输出数组，长度 MECANUM_WHEEL_COUNT，单位 rpm
  * @retval true 成功；false 未初始化、指针为空或 max_rpm <= 0
  * @note   等比缩放可以保持运动方向不变，避免四轮各自限幅导致跑偏。
  */
bool Mecanum_InverseLimited(float vx, float vy, float omega, float max_rpm,
                            float wheel_rpm[MECANUM_WHEEL_COUNT]);

/**
  * @brief  正解：由四个轮子的实际转速计算车体速度。
  * @param  wheel_rpm 输入数组，长度 MECANUM_WHEEL_COUNT，单位 rpm
  * @param  vx        输出前进速度，m/s，不能为 NULL
  * @param  vy        输出左移速度，m/s，不能为 NULL
  * @param  omega     输出自转角速度，rad/s，不能为 NULL
  * @retval true 成功；false 未初始化或指针为空
  */
bool Mecanum_Forward(const float wheel_rpm[MECANUM_WHEEL_COUNT],
                     float *vx, float *vy, float *omega);

#ifdef __cplusplus
}
#endif

#endif /* COMPONENTS_MECANUM_H */