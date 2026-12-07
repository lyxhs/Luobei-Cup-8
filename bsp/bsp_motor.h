/**
  ******************************************************************************
  * @file    bsp_motor.h
  * @brief   MG310 直流减速电机 + AT8236 驱动（BSP 层）
  * @details 提供 4 路电机的 PWM 占空比输出与 AB 相编码器测速，
  *          不含任何控制算法。
  *
*          硬件映射（与 ROBOCAP_PRO 新板一致）：
 *
 *          | 电机 | IN1            | IN2            | 编码器 A | 编码器 B | 编码器定时器 |
 *          |------|----------------|----------------|----------|----------|--------------|
 *          | M1   | PC8 TIM8_CH3   | PC9 TIM8_CH4   | PA9  A1  | PA8  B1  | TIM1         |
 *          | M2   | PC6 TIM8_CH1   | PC7 TIM8_CH2   | PB5  A2  | PB4  B2  | TIM3         |
 *          | M3   | PB10 TIM2_CH3  | PB11 TIM2_CH4  | PA1  A3  | PA0  B3  | TIM5         |
 *          | M4   | PA15 TIM2_CH1  | PB3  TIM2_CH2  | PB7  A4  | PB6  B4  | TIM4         |
 *
 *          AT8236：IN1/IN2 是两路独立的半桥输入，**IN1 必须常高或常低，PWM 只能给 IN2**。
 *            正转：IN1 = 恒高（CCR = ARR+1），IN2 = PWM，占空比 (100 - 驱动百分比)
 *            反转：IN1 = 恒低（CCR = 0），    IN2 = PWM，占空比 驱动百分比
 *            停止：IN1 = 0，IN2 = 0（惰行）
 *          不能把 IN1 也打成 PWM：那样每个 PWM 周期都会出现 IN1=IN2=0 的待机态，
 *          10 kHz 下电机只会抖动甚至完全不转（这是旧版驱动的 bug）。
 *          TIM8 是高级定时器，启动 PWM 后必须开 MOE。
  *
  *          使用顺序（应用层）：
  *            1. CubeMX 生成的 MX_TIMx_Init() 已在 main() 中调用；
  *            2. BSP_Motor_Init()                     只调用一次；
  *            3. 每 10 ms 调用一次 BSP_Motor_Update()  刷新转速；
  *            4. BSP_Motor_SetDuty() 输出，BSP_Motor_GetSpeedRpm() 读取。
  ******************************************************************************
  */

#ifndef __BSP_MOTOR_H
#define __BSP_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* ============================ 参数配置 ==================================== */

/**
  * @brief 输出轴旋转一圈对应的编码器计数。
  *        PCB1 电机默认按 11 线 × 4 倍频 × 20 减速比 = 880 计算。
  *        左右轮速比不一致时需逐轮标定。
  */
#define BSP_MOTOR_COUNTS_PER_REV        (880.0f)

/** @brief 转速一阶低通滤波时间常数，单位 s；设为 0 表示不滤波。 */
#define BSP_MOTOR_SPEED_FILTER_TAU      (0.02f)

/** @brief 占空比死区，|duty| 小于该值时停止输出。 */
#define BSP_MOTOR_DUTY_DEADBAND         (0.001f)

/** @brief AT8236 IN1=1 方向的最小驱动百分比。 */
#define BSP_MOTOR_MIN_IN1_HIGH_PCT      (8.0f)

/** @brief AT8236 IN1=0 方向的最小驱动百分比。 */
#define BSP_MOTOR_MIN_IN1_LOW_PCT       (8.0f)

/* ============================ 类型定义 ==================================== */

/**
  * @brief 电机编号，与 CubeMX 中的 M1~M4 标签一一对应。
  */
typedef enum
{
    BSP_MOTOR_1 = 0,        /**< M1：IN1 PC8 / IN2 PC9（TIM8_CH3/4），编码器 TIM1，物理=右后 CN3 */
    BSP_MOTOR_2 = 1,        /**< M2：IN1 PC6 / IN2 PC7（TIM8_CH1/2），编码器 TIM3，物理=右前 CN2 */
    BSP_MOTOR_3 = 2,        /**< M3：IN1 PB10 / IN2 PB11（TIM2_CH3/4），编码器 TIM5，物理=左后 CN4 */
    BSP_MOTOR_4 = 3,        /**< M4：IN1 PA15 / IN2 PB3（TIM2_CH1/2），编码器 TIM4，物理=左前 CN5 */
    BSP_MOTOR_COUNT = 4     /**< 电机数量 */
} BSP_MotorId_t;

/* ============================ 初始化和周期任务 ============================ */

/**
  * @brief  初始化电机驱动：配置 4 路定时器为编码器模式、启动 PWM。
  * @note   必须在 CubeMX 生成的 MX_GPIO_Init()/MX_TIMx_Init() 之后调用，
  *         且整套系统只调用一次。初始化后占空比为 0，电机停止。
  * @retval None
  */
void BSP_Motor_Init(void);

/**
  * @brief  周期性更新编码器增量并刷新转速。
  * @note   建议在 10 ms 周期任务或定时器中断中调用。调用间隔过短（<1 ms）
  *         会被忽略；间隔过长会降低测速精度，最长不要超过 100 ms。
  * @retval None
  */
void BSP_Motor_Update(void);

/* ============================ 输出控制 ==================================== */

/**
  * @brief  设置单路电机占空比（开环）。
  * @param  id   电机编号
  * @param  duty 占空比，范围 -1.0 ~ +1.0，正值对应编码器计数增大的方向
  *              （若方向相反可调用 BSP_Motor_SetDriveInvert() 修正）
  * @retval None
  */
void BSP_Motor_SetDuty(BSP_MotorId_t id, float duty);

/* ============================ 数据读取 ==================================== */

/**
  * @brief  读取滤波后的输出轴转速。
  * @param  id 电机编号
  * @retval 转速，rpm；编号非法时返回 0
  */
float BSP_Motor_GetSpeedRpm(BSP_MotorId_t id);

/* ============================ 方向校准 ==================================== */

/**
  * @brief  设置电机输出方向是否取反。
  * @param  id      电机编号
  * @param  invert  true：取反；false：正常
  * @note   仅影响后续输出，建议初始化后调用一次。若给正电压电机反转，
  *         可调用本函数，或直接对调电机两根电源线。
  * @retval None
  */
void BSP_Motor_SetDriveInvert(BSP_MotorId_t id, bool invert);

/**
  * @brief  设置编码器计数方向是否取反。
  * @param  id      电机编号
  * @param  invert  true：取反；false：正常
  * @note   仅影响后续 Update 的增量与累计值，建议初始化后调用一次。
  * @retval None
  */
void BSP_Motor_SetEncoderInvert(BSP_MotorId_t id, bool invert);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_MOTOR_H */