/**
  ******************************************************************************
  * @file    bsp_motor.c
  * @brief   MG310 直流减速电机 + TB6612FNG 驱动实现（BSP 层）
  * @details
  *          PWM      ：TIM2 四通道，10 kHz（PSC=71，ARR=99），占空比 0~ARR。
  *          方向     ：每个 H 桥通道只占用 1 个 GPIO，接 TB6612 的 IN1；
  *                     IN2 接 PWM，PWMA/PWMB 固定接 3.3 V，STBY 按驱动片分组使能。真值表：
  *                       IN1=0, IN2=duty  -> 正转，平均电压 +duty*Vbat
  *                       IN1=1, IN2=duty  -> 反转，平均电压 -(1-duty)*Vbat
  *                       IN1=0, IN2=0     -> 惰行
  *                       IN1=1, IN2=1     -> 短路制动
  *                     因此反转时驱动内部自动取互补占空比（1-|duty|）。
  *          编码器   ：TIM1/TIM5/TIM3/TIM8 正交编码器模式（TI12，4 倍频），
  *                     16 位计数器，读取增量后换算为转速。
  *          电池电压 ：ADC1_IN12(PC2) + DMA 循环采样，用于电压->占空比换算。
  *
  * @note    本文件不修改 CubeMX 生成的任何文件；四路编码器定时器在
  *          BSP_Motor_Init() 中重新配置为编码器模式（CubeMX 生成的是
  *          Input Capture 配置，不能直接计数）。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "bsp_motor.h"
#include "main.h"

#include <stddef.h>

/* Private define ------------------------------------------------------------*/
#define BSP_MOTOR_ADC_SAMPLES       (8U)        /* ADC DMA 缓冲区长度 */
#define BSP_MOTOR_PI                (3.14159265f)
#define BSP_MOTOR_MIN_DT_S          (0.001f)    /* Update 最小间隔，防止除零 */
#define BSP_MOTOR_MIN_PIN_VOLTAGE   (0.05f)     /* 采样脚电压下限，低于此值认为未接线 */

/* Private variables ---------------------------------------------------------*/
/* CubeMX 生成的外设句柄，定义在 Core/Src/main.c */
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim5;
extern TIM_HandleTypeDef htim8;
extern ADC_HandleTypeDef hadc1;

/* Private types -------------------------------------------------------------*/
/**
  * @brief 单个电机的硬件资源映射。
  */
typedef struct
{
    TIM_HandleTypeDef *pwm;         /**< PWM 定时器句柄 */
    uint32_t           pwm_channel; /**< PWM 通道 */
    GPIO_TypeDef      *dir_port;    /**< 方向引脚端口（接 TB6612 IN1） */
    uint16_t           dir_pin;     /**< 方向引脚 */
    TIM_HandleTypeDef *enc;         /**< 编码器定时器句柄 */
    uint8_t            driver;      /**< 所属 TB6612 片号：0 -> PC0，1 -> PC1 */
} BSP_MotorHw_t;

/* Private macro -------------------------------------------------------------*/
/* 电机 M1~M4 的硬件映射，顺序必须与 BSP_MotorId_t 一致 */
static const BSP_MotorHw_t s_hw[BSP_MOTOR_COUNT] =
{
    { &htim2, TIM_CHANNEL_2, GPIOB, GPIO_PIN_12, &htim1, 0U },  /* M1 */
    { &htim2, TIM_CHANNEL_1, GPIOB, GPIO_PIN_13, &htim5, 0U },  /* M2 */
    { &htim2, TIM_CHANNEL_3, GPIOB, GPIO_PIN_14, &htim3, 1U },  /* M3 */
    { &htim2, TIM_CHANNEL_4, GPIOB, GPIO_PIN_15, &htim8, 1U },  /* M4 */
};

/* 两片 TB6612 的 STBY 引脚 */
static GPIO_TypeDef * const s_stby_port[2] = { GPIOC, GPIOC };
static const uint16_t s_stby_pin[2]        = { GPIO_PIN_0, GPIO_PIN_1 };

/* 运行状态 */
static uint16_t s_last_cnt[BSP_MOTOR_COUNT];    /* 上次读取的计数器值 */
static int16_t  s_delta_cnt[BSP_MOTOR_COUNT];   /* 最近一次增量 */
static int32_t  s_total_cnt[BSP_MOTOR_COUNT];   /* 累计计数 */
static float    s_speed_rpm[BSP_MOTOR_COUNT];   /* 滤波后转速 */
static float    s_duty[BSP_MOTOR_COUNT];        /* 当前占空比（已应用方向取反） */
static uint8_t  s_drive_inv[BSP_MOTOR_COUNT];   /* 输出方向取反标志 */
static uint8_t  s_enc_inv[BSP_MOTOR_COUNT];     /* 编码器方向取反标志 */
static uint8_t  s_state[BSP_MOTOR_COUNT];       /* BSP_MotorState_t */

static uint32_t s_last_cycles;                  /* 上次 Update 的 DWT 周期数 */
static float    s_battery_divider;              /* 电池分压比 */
static float    s_vbat;                         /* 滤波后的电池电压 */
static uint8_t  s_enabled;                      /* STBY 状态 */
static uint8_t  s_initialized;                  /* 初始化标志 */
static volatile uint16_t s_adc_buf[BSP_MOTOR_ADC_SAMPLES]; /* ADC DMA 目标缓冲区 */

/* Private function prototypes -----------------------------------------------*/
static bool     bsp_motor_is_valid(BSP_MotorId_t id);
static void     bsp_motor_timebase_init(void);
static void     bsp_motor_adc_init(void);
static void     bsp_motor_apply_output(BSP_MotorId_t id);
static void     bsp_motor_update_battery(void);

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  检查电机编号是否合法。
  * @param  id 电机编号
  * @retval true 合法；false 越界
  */
static bool bsp_motor_is_valid(BSP_MotorId_t id)
{
    return ((uint32_t)id < (uint32_t)BSP_MOTOR_COUNT) ? true : false;
}

/**
  * @brief  使能 DWT 周期计数器，用于微秒级测速时间基准。
  * @note   Cortex-M3 的 DWT CYCCNT 在 72 MHz 下约 59.6 s 回绕一次，
  *         代码中一律使用无符号差值计算，回绕安全。
  * @retval None
  */
static void bsp_motor_timebase_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
  * @brief  启动 ADC1 + DMA 循环采样电池电压。
  * @note   采样失败不阻塞电机驱动，此时电压换算回退到标称电池电压。
  * @retval None
  */
static void bsp_motor_adc_init(void)
{
    (void)HAL_ADCEx_Calibration_Start(&hadc1);
    (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(void *)s_adc_buf, BSP_MOTOR_ADC_SAMPLES);
}

/**
  * @brief  按当前占空比写方向引脚和 PWM 比较值。
  * @param  id 电机编号
  * @retval None
  */
static void bsp_motor_apply_output(BSP_MotorId_t id)
{
    const BSP_MotorHw_t *hw = &s_hw[id];
    float   duty = s_duty[id];
    float   arr  = (float)hw->pwm->Init.Period;
    uint32_t ccr;
    GPIO_PinState dir;

    if (duty > BSP_MOTOR_DUTY_DEADBAND)
    {
        /* 正转：IN1=0，IN2=PWM，平均电压 = duty * Vbat */
        dir = GPIO_PIN_RESET;
        ccr = (uint32_t)(duty * arr + 0.5f);
    }
    else if (duty < -BSP_MOTOR_DUTY_DEADBAND)
    {
        /* 反转：IN1=1，IN2=PWM，平均电压 = -(1 - |duty|) * Vbat */
        dir = GPIO_PIN_SET;
        ccr = (uint32_t)((1.0f + duty) * arr + 0.5f);
    }
    else
    {
        /* 惰行：IN1=0，IN2=0 */
        dir = GPIO_PIN_RESET;
        ccr = 0U;
    }

    HAL_GPIO_WritePin(hw->dir_port, hw->dir_pin, dir);
    __HAL_TIM_SET_COMPARE(hw->pwm, hw->pwm_channel, ccr);
}

/**
  * @brief  采样并滤波电池电压。
  * @retval None
  */
static void bsp_motor_update_battery(void)
{
    uint32_t sum = 0U;
    uint32_t i;
    float    vpin;
    float    vbat;

    for (i = 0U; i < BSP_MOTOR_ADC_SAMPLES; i++)
    {
        sum += s_adc_buf[i];
    }

    vpin = ((float)sum / (float)BSP_MOTOR_ADC_SAMPLES)
           * BSP_MOTOR_ADC_VREF / BSP_MOTOR_ADC_FULL_SCALE;
    vbat = vpin * s_battery_divider;

    /* 分压未接线时采样脚接近 0 V，回退到标称值，避免除零和异常输出 */
    if (vpin < BSP_MOTOR_MIN_PIN_VOLTAGE)
    {
        vbat = BSP_MOTOR_NOMINAL_BATTERY;
    }

    s_vbat += BSP_MOTOR_VBAT_FILTER_ALPHA * (vbat - s_vbat);
}

/* Exported functions --------------------------------------------------------*/

void BSP_Motor_Init(void)
{
    TIM_Encoder_InitTypeDef enc = {0};
    uint32_t i;

    if (s_initialized != 0U)
    {
        return;
    }

    /* 四路编码器统一配置为正交编码器模式，TI1/TI2 双边沿计数（4 倍频） */
    enc.EncoderMode  = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity  = TIM_ICPOLARITY_RISING;
    enc.IC2Polarity  = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    /* 8 次采样滤波，抑制 MG310 电刷换向噪声；不影响 1000 rpm 以内的计数 */
    enc.IC1Filter    = 6U;
    enc.IC2Filter    = 6U;

    for (i = 0U; i < (uint32_t)BSP_MOTOR_COUNT; i++)
    {
        s_last_cnt[i]  = 0U;
        s_delta_cnt[i] = 0;
        s_total_cnt[i] = 0;
        s_speed_rpm[i] = 0.0f;
        s_duty[i]      = 0.0f;
        s_drive_inv[i] = 0U;
        s_enc_inv[i]   = 0U;
        s_state[i]     = (uint8_t)BSP_MOTOR_STATE_COAST;

        /* 重新配置为编码器模式并启动计数 */
        (void)HAL_TIM_Encoder_Init(s_hw[i].enc, &enc);
        __HAL_TIM_SET_COUNTER(s_hw[i].enc, 0U);
        (void)HAL_TIM_Encoder_Start(s_hw[i].enc, TIM_CHANNEL_ALL);

        /* 启动 PWM，初始占空比 0、方向 0（惰行） */
        (void)HAL_TIM_PWM_Start(s_hw[i].pwm, s_hw[i].pwm_channel);
        __HAL_TIM_SET_COMPARE(s_hw[i].pwm, s_hw[i].pwm_channel, 0U);
        HAL_GPIO_WritePin(s_hw[i].dir_port, s_hw[i].dir_pin, GPIO_PIN_RESET);
    }

    for (i = 0U; i < BSP_MOTOR_ADC_SAMPLES; i++)
    {
        s_adc_buf[i] = 0U;
    }

    s_battery_divider = BSP_MOTOR_BATTERY_DIVIDER;
    s_vbat            = BSP_MOTOR_NOMINAL_BATTERY;
    s_enabled         = 0U;

    bsp_motor_timebase_init();
    bsp_motor_adc_init();

    /* STBY 拉高，占空比为 0，上电后电机不会转动 */
    BSP_Motor_SetEnable(true);

    s_last_cycles = DWT->CYCCNT;
    s_initialized = 1U;
}

void BSP_Motor_Update(void)
{
    uint32_t now;
    uint32_t elapsed;
    float    dt;
    uint32_t i;

    if (s_initialized == 0U)
    {
        return;
    }

    now     = DWT->CYCCNT;
    elapsed = now - s_last_cycles;

    /* 小于 1 ms 的重复调用直接忽略，避免测速结果被抖动放大 */
    if (elapsed < (SystemCoreClock / 1000U))
    {
        return;
    }

    dt = (float)elapsed / (float)SystemCoreClock;
    if (dt < BSP_MOTOR_MIN_DT_S)
    {
        return;
    }
    s_last_cycles = now;

    for (i = 0U; i < (uint32_t)BSP_MOTOR_COUNT; i++)
    {
        uint16_t cnt;
        int32_t  delta;
        float    raw_rpm;

        /* 16 位计数器无符号相减再转有符号，计数器回绕时依然正确 */
        cnt   = (uint16_t)__HAL_TIM_GET_COUNTER(s_hw[i].enc);
        delta = (int32_t)(int16_t)(uint16_t)(cnt - s_last_cnt[i]);
        s_last_cnt[i] = cnt;

        if (s_enc_inv[i] != 0U)
        {
            delta = -delta;
        }
        if (delta > 32767)
        {
            delta = 32767;
        }
        if (delta < -32768)
        {
            delta = -32768;
        }

        s_delta_cnt[i] = (int16_t)delta;
        s_total_cnt[i] += delta;

        raw_rpm = ((float)delta * 60.0f) / (BSP_MOTOR_COUNTS_PER_REV * dt);

        if (BSP_MOTOR_SPEED_FILTER_TAU > 0.0f)
        {
            float alpha = dt / (BSP_MOTOR_SPEED_FILTER_TAU + dt);
            s_speed_rpm[i] += alpha * (raw_rpm - s_speed_rpm[i]);
        }
        else
        {
            s_speed_rpm[i] = raw_rpm;
        }
    }

    bsp_motor_update_battery();
}

void BSP_Motor_SetDuty(BSP_MotorId_t id, float duty)
{
    /* 本函数是"占空比直通"：duty 必须线性对应输出电压（-1.0~+1.0 = -100%~+100%）。
     * MG310 的静摩擦死区补偿不要加在这里，因为那会把 duty 变成
     * "0.55~1.0 的映射"，带来三个问题：
     *   ① 零点不连续：duty=0 输出 0，duty=0.001 却输出 0.55，低速会抖动；
     *   ② 速度环增益（斜率 0.45）与偏置（0.55）全变，PID 参数必须全部重整定；
     *   ③ BSP_Motor_SetVoltage() 内部也走本函数，其返回值按未补偿的 duty 计算，
     *      会与实际输出电压不符。
     * 正确做法：在应用层对 PID 输出做"只抬升小输出"的前馈补偿，保持本函数线性。 */
    if (bsp_motor_is_valid(id) == false)
    {
        return;
    }

    if (duty > 1.0f)
    {
        duty = 1.0f;
    }
    else if (duty < -1.0f)
    {
        duty = -1.0f;
    }
    else
    {
        /* 保持原值 */
    }

    if (s_drive_inv[id] != 0U)
    {
        duty = -duty;
    }

    s_duty[id]  = duty;
    s_state[id] = ((duty > BSP_MOTOR_DUTY_DEADBAND) || (duty < -BSP_MOTOR_DUTY_DEADBAND))
                  ? (uint8_t)BSP_MOTOR_STATE_RUN
                  : (uint8_t)BSP_MOTOR_STATE_COAST;

    bsp_motor_apply_output(id);
}

float BSP_Motor_SetVoltage(BSP_MotorId_t id, float voltage)
{
    float vbat;
    float duty;

    if (bsp_motor_is_valid(id) == false)
    {
        return 0.0f;
    }

    if (voltage > BSP_MOTOR_MAX_VOLTAGE)
    {
        voltage = BSP_MOTOR_MAX_VOLTAGE;
    }
    else if (voltage < -BSP_MOTOR_MAX_VOLTAGE)
    {
        voltage = -BSP_MOTOR_MAX_VOLTAGE;
    }
    else
    {
        /* 保持原值 */
    }

    vbat = s_vbat;
    if (vbat < 1.0f)
    {
        vbat = BSP_MOTOR_NOMINAL_BATTERY;
    }

    duty = voltage / vbat;
    if (duty > 1.0f)
    {
        duty = 1.0f;
    }
    else if (duty < -1.0f)
    {
        duty = -1.0f;
    }
    else
    {
        /* 保持原值 */
    }

    BSP_Motor_SetDuty(id, duty);

    return duty * vbat;
}

void BSP_Motor_Brake(BSP_MotorId_t id)
{
    const BSP_MotorHw_t *hw;

    if (bsp_motor_is_valid(id) == false)
    {
        return;
    }

    hw = &s_hw[id];
    s_duty[id]  = 0.0f;
    s_state[id] = (uint8_t)BSP_MOTOR_STATE_BRAKE;

    /* IN1=1，IN2=1：H 桥下管短路制动 */
    HAL_GPIO_WritePin(hw->dir_port, hw->dir_pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(hw->pwm, hw->pwm_channel, (uint32_t)hw->pwm->Init.Period);
}

void BSP_Motor_Coast(BSP_MotorId_t id)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return;
    }

    s_duty[id]  = 0.0f;
    s_state[id] = (uint8_t)BSP_MOTOR_STATE_COAST;
    bsp_motor_apply_output(id);
}

void BSP_Motor_StopAll(void)
{
    uint32_t i;

    for (i = 0U; i < (uint32_t)BSP_MOTOR_COUNT; i++)
    {
        BSP_Motor_Coast((BSP_MotorId_t)i);
    }
}

void BSP_Motor_SetEnable(bool enable)
{
    uint32_t i;

    for (i = 0U; i < 2U; i++)
    {
        HAL_GPIO_WritePin(s_stby_port[i], s_stby_pin[i],
                          (enable == true) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }

    s_enabled = (enable == true) ? 1U : 0U;

    for (i = 0U; i < (uint32_t)BSP_MOTOR_COUNT; i++)
    {
        if (enable == false)
        {
            /* 待机前先清零输出，重新使能时不会突然转动 */
            s_duty[i]  = 0.0f;
            s_state[i] = (uint8_t)BSP_MOTOR_STATE_COAST;
            bsp_motor_apply_output((BSP_MotorId_t)i);
        }
        else if (s_state[i] == (uint8_t)BSP_MOTOR_STATE_BRAKE)
        {
            BSP_Motor_Brake((BSP_MotorId_t)i);
        }
        else
        {
            bsp_motor_apply_output((BSP_MotorId_t)i);
        }
    }
}

bool BSP_Motor_IsEnabled(void)
{
    return (s_enabled != 0U) ? true : false;
}

float BSP_Motor_GetSpeedRpm(BSP_MotorId_t id)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return 0.0f;
    }

    return s_speed_rpm[id];
}

float BSP_Motor_GetSpeedMps(BSP_MotorId_t id)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return 0.0f;
    }

    return (s_speed_rpm[id] / 60.0f) * BSP_MOTOR_PI
           * (BSP_MOTOR_WHEEL_DIAMETER_MM / 1000.0f);
}

int16_t BSP_Motor_GetDeltaCounts(BSP_MotorId_t id)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return 0;
    }

    return s_delta_cnt[id];
}

int32_t BSP_Motor_GetTotalCounts(BSP_MotorId_t id)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return 0;
    }

    return s_total_cnt[id];
}

float BSP_Motor_GetDistanceMeters(BSP_MotorId_t id)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return 0.0f;
    }

    return ((float)s_total_cnt[id] / BSP_MOTOR_COUNTS_PER_REV) * BSP_MOTOR_PI
           * (BSP_MOTOR_WHEEL_DIAMETER_MM / 1000.0f);
}

void BSP_Motor_ResetDistance(BSP_MotorId_t id)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return;
    }

    s_total_cnt[id] = 0;
}

float BSP_Motor_GetBatteryVoltage(void)
{
    if (s_vbat < 1.0f)
    {
        return BSP_MOTOR_NOMINAL_BATTERY;
    }

    return s_vbat;
}

void BSP_Motor_GetInfo(BSP_MotorId_t id, BSP_MotorInfo_t *info)
{
    if (info == NULL)
    {
        return;
    }

    if (bsp_motor_is_valid(id) == false)
    {
        *info = (BSP_MotorInfo_t){0};
        return;
    }

    info->speed_rpm    = s_speed_rpm[id];
    info->speed_mps    = BSP_Motor_GetSpeedMps(id);
    info->delta_counts = s_delta_cnt[id];
    info->total_counts = s_total_cnt[id];
    info->distance_m   = BSP_Motor_GetDistanceMeters(id);
    info->duty         = s_duty[id];
    info->voltage      = s_duty[id] * s_vbat;
    info->state        = (BSP_MotorState_t)s_state[id];
}

void BSP_Motor_SetDriveInvert(BSP_MotorId_t id, bool invert)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return;
    }

    s_drive_inv[id] = (invert == true) ? 1U : 0U;

    /* 立即按新方向重新输出当前占空比 */
    bsp_motor_apply_output(id);
}

void BSP_Motor_SetEncoderInvert(BSP_MotorId_t id, bool invert)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return;
    }

    s_enc_inv[id] = (invert == true) ? 1U : 0U;
}

void BSP_Motor_SetBatteryDivider(float divider)
{
    if (divider > 0.0f)
    {
        s_battery_divider = divider;
    }
}