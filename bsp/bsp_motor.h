/**
  ******************************************************************************
  * @file    bsp_motor.h
  * @brief   MG310 直流减速电机 + AT8236 驱动（BSP 层）
  * @details 提供 4 路电机的 PWM 电压输出、AB 相编码器测速/里程读取、
  *          电池电压采样，不含任何控制算法。
  *
  *          硬件映射（与 PCB1 v1.0 一致）：
  *
  *          | 电机 | PWM            | 方向 | 编码器 A | 编码器 B | 编码器定时器 |
  *          |------|----------------|------|----------|----------|--------------|
  *          | M1   | PB3  TIM2_CH2  | PB15 | PA9  A1  | PA8  B1  | TIM1         |
  *          | M2   | PA15 TIM2_CH1  | PB14 | PA1  A2  | PA0  B2  | TIM5         |
  *          | M3   | PB10 TIM2_CH3  | PB13 | PB4  A3  | PB5  B3  | TIM3         |
  *          | M4   | PB11 TIM2_CH4  | PB12 | PC7  A4  | PC6  B4  | TIM8         |
  *
  *          AT8236：IN1 = 方向，IN2 = PWM。IN1=1 时平均电压 (1-D)*Vbat，
  *          IN1=0 时平均电压 -D*Vbat。PC0/PC1 是 BMI088 片选，不可占用。
  *
  *          使用顺序（应用层）：
  *            1. CubeMX 生成的 MX_TIMx_Init()/MX_ADC1_Init() 已在 main() 中调用；
  *            2. BSP_Motor_Init()                     只调用一次；
  *            3. 每 10 ms 调用一次 BSP_Motor_Update()  刷新转速、电压；
  *            4. BSP_Motor_SetVoltage()/SetDuty() 输出，其余 Get 函数读取。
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

/** @brief 车轮直径，单位 mm，仅用于线速度/里程换算。 */
#define BSP_MOTOR_WHEEL_DIAMETER_MM     (65.0f)

/** @brief 单路电机允许的最大电压，单位 V，正负对称限幅。 */
#define BSP_MOTOR_MAX_VOLTAGE           (7.4f)

/** @brief 电池标称电压，单位 V；ADC 未接线或读数异常时作为后备值。 */
#define BSP_MOTOR_NOMINAL_BATTERY       (7.4f)

/**
  * @brief 电池采样分压比，等于 Vbat / Vadc。
  *        若板子为 1/11 分压则填 11.0。可用 BSP_Motor_SetBatteryDivider()
  *        在运行时校准，无需重新编译。
  */
#define BSP_MOTOR_BATTERY_DIVIDER       (11.0f)

/** @brief ADC 参考电压，单位 V。 */
#define BSP_MOTOR_ADC_VREF              (3.3f)

/** @brief 12 位 ADC 满量程。 */
#define BSP_MOTOR_ADC_FULL_SCALE        (4095.0f)

/** @brief 转速一阶低通滤波时间常数，单位 s；设为 0 表示不滤波。 */
#define BSP_MOTOR_SPEED_FILTER_TAU      (0.02f)

/** @brief 电池电压一阶低通系数（每次 BSP_Motor_Update() 生效），范围 (0, 1]。 */
#define BSP_MOTOR_VBAT_FILTER_ALPHA     (0.10f)

/** @brief 占空比死区，|duty| 小于该值时停止输出。 */
#define BSP_MOTOR_DUTY_DEADBAND         (0.001f)

/** @brief AT8236 IN1=1 方向的最小驱动百分比。 */
#define BSP_MOTOR_MIN_IN1_HIGH_PCT      (50.0f)

/** @brief AT8236 IN1=0 方向的最小驱动百分比。 */
#define BSP_MOTOR_MIN_IN1_LOW_PCT       (15.0f)

/* ============================ 类型定义 ==================================== */

/**
  * @brief 电机编号，与 CubeMX 中的 M1~M4 标签一一对应。
  */
typedef enum
{
    BSP_MOTOR_1 = 0,        /**< M1 左前：PWM PB3 / TIM2_CH2，方向 PB15，编码器 TIM1 */
    BSP_MOTOR_2 = 1,        /**< M2 左后：PWM PA15 / TIM2_CH1，方向 PB14，编码器 TIM5 */
    BSP_MOTOR_3 = 2,        /**< M3 右前：PWM PB10 / TIM2_CH3，方向 PB13，编码器 TIM3 */
    BSP_MOTOR_4 = 3,        /**< M4 右后：PWM PB11 / TIM2_CH4，方向 PB12，编码器 TIM8 */
    BSP_MOTOR_COUNT = 4     /**< 电机数量 */
} BSP_MotorId_t;

/**
  * @brief 电机当前输出状态。
  */
typedef enum
{
    BSP_MOTOR_STATE_COAST = 0,  /**< 停止：IN1=0，IN2=0 */
    BSP_MOTOR_STATE_RUN   = 1,  /**< 驱动：按占空比输出 */
    BSP_MOTOR_STATE_BRAKE = 2   /**< 制动：AT8236 与 COAST 同为 IN1=0/IN2=0 */
} BSP_MotorState_t;

/**
  * @brief 单路电机的完整状态快照，用于调试或上层控制读取。
  */
typedef struct
{
    float            speed_rpm;     /**< 滤波后的输出轴转速，rpm，正负表示方向 */
    float            speed_mps;     /**< 线速度，m/s */
    int16_t          delta_counts;  /**< 最近一次 Update 的编码器增量 */
    int32_t          total_counts;  /**< 累计编码器计数（可用于里程） */
    float            distance_m;    /**< 累计里程，m */
    float            duty;          /**< 当前占空比，-1.0 ~ +1.0 */
    float            voltage;       /**< 当前等效电机电压，V */
    BSP_MotorState_t state;         /**< 当前输出状态 */
} BSP_MotorInfo_t;

/* ============================ 初始化和周期任务 ============================ */

/**
  * @brief  初始化电机驱动：配置 4 路定时器为编码器模式、启动 PWM 和 ADC+DMA。
  * @note   必须在 CubeMX 生成的 MX_GPIO_Init()/MX_TIMx_Init()/MX_ADC1_Init()
  *         之后调用，且整套系统只调用一次。初始化后占空比为 0，电机停止。
  * @retval None
  */
void BSP_Motor_Init(void);

/**
  * @brief  周期性更新编码器增量、转速和电池电压。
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

/**
  * @brief  设置单路电机电压（开环电压输出）。
  * @param  id      电机编号
  * @param  voltage 目标电压，单位 V，范围 ±BSP_MOTOR_MAX_VOLTAGE；
  *                 内部按实测电池电压换算成占空比并限幅。
  * @retval 限幅后实际输出的等效电压，单位 V
  */
float BSP_Motor_SetVoltage(BSP_MotorId_t id, float voltage);

/**
  * @brief  单路停止（AT8236：IN1=0，IN2=0）。
  * @param  id 电机编号
  * @retval None
  */
void BSP_Motor_Brake(BSP_MotorId_t id);

/**
  * @brief  单路停止（AT8236：IN1=0，IN2=0）。
  * @param  id 电机编号
  * @retval None
  */
void BSP_Motor_Coast(BSP_MotorId_t id);

/**
  * @brief  四路全部停止。
  * @retval None
  */
void BSP_Motor_StopAll(void);

/**
  * @brief  使能/关闭电机输出。
  * @param  enable true：正常工作；false：清零占空比并停止
  * @note   AT8236 没有 STBY，本函数只做软件使能。
  * @retval None
  */
void BSP_Motor_SetEnable(bool enable);

/**
  * @brief  查询电机输出是否处于使能状态。
  * @retval true 已使能；false 已关闭
  */
bool BSP_Motor_IsEnabled(void);

/* ============================ 数据读取 ==================================== */

/**
  * @brief  读取滤波后的输出轴转速。
  * @param  id 电机编号
  * @retval 转速，rpm；编号非法时返回 0
  */
float BSP_Motor_GetSpeedRpm(BSP_MotorId_t id);

/**
  * @brief  读取线速度。
  * @param  id 电机编号
  * @retval 线速度，m/s；编号非法时返回 0
  */
float BSP_Motor_GetSpeedMps(BSP_MotorId_t id);

/**
  * @brief  读取最近一次 Update 的编码器增量（原始计数，带方向符号，未滤波）。
  * @param  id 电机编号
  * @retval 编码器增量；编号非法时返回 0
  */
int16_t BSP_Motor_GetDeltaCounts(BSP_MotorId_t id);

/**
  * @brief  读取累计编码器计数。
  * @param  id 电机编号
  * @retval 累计计数；编号非法时返回 0
  */
int32_t BSP_Motor_GetTotalCounts(BSP_MotorId_t id);

/**
  * @brief  读取累计里程。
  * @param  id 电机编号
  * @retval 里程，m；编号非法时返回 0
  */
float BSP_Motor_GetDistanceMeters(BSP_MotorId_t id);

/**
  * @brief  清零累计计数和里程（不影响当前转速）。
  * @param  id 电机编号
  * @retval None
  */
void BSP_Motor_ResetDistance(BSP_MotorId_t id);

/**
  * @brief  读取电池电压（ADC1_IN12，经低通滤波）。
  * @retval 电池电压，V；ADC 未接线时返回 BSP_MOTOR_NOMINAL_BATTERY
  */
float BSP_Motor_GetBatteryVoltage(void);

/**
  * @brief  读取单路电机的完整状态快照。
  * @param  id   电机编号
  * @param  info 输出结构体指针，不能为 NULL
  * @retval None
  */
void BSP_Motor_GetInfo(BSP_MotorId_t id, BSP_MotorInfo_t *info);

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

/**
  * @brief  运行时校准电池分压比。
  * @param  divider Vbat / Vadc，必须大于 0
  * @retval None
  */
void BSP_Motor_SetBatteryDivider(float divider);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_MOTOR_H */