#include "bsp_motor.h"
#include "main.h"

/* Private define ------------------------------------------------------------*/
#define BSP_MOTOR_MIN_DT_S          (0.001f)    /* Update 最小间隔，防止除零 */

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;
extern TIM_HandleTypeDef htim8;

typedef struct
{
    TIM_HandleTypeDef *pwm;
    uint32_t           ch_in1;
    uint32_t           ch_in2;
    TIM_HandleTypeDef *enc;
} BSP_MotorHw_t;

/* 新板 AT8236：IN1 恒高/恒低定方向，PWM 只给 IN2（见 bsp_motor_apply_output） */
static const BSP_MotorHw_t s_hw[BSP_MOTOR_COUNT] =
{
    { &htim8, TIM_CHANNEL_3, TIM_CHANNEL_4, &htim1 },  /* M1: PC8/PC9,   ENC TIM1 */
    { &htim8, TIM_CHANNEL_1, TIM_CHANNEL_2, &htim3 },  /* M2: PC6/PC7,   ENC TIM3 */
    { &htim2, TIM_CHANNEL_3, TIM_CHANNEL_4, &htim5 },  /* M3: PB10/PB11, ENC TIM5 */
    { &htim2, TIM_CHANNEL_1, TIM_CHANNEL_2, &htim4 },  /* M4: PA15/PB3,  ENC TIM4 */
};

/* 新板四路接线极性一致，BSP 层默认不取反；应用层会按 CFG_*_INVERT_MASK 覆盖 */
static const uint8_t s_drive_inv_default[BSP_MOTOR_COUNT] = { 0U, 0U, 0U, 0U };
static const uint8_t s_enc_inv_default[BSP_MOTOR_COUNT]   = { 0U, 0U, 0U, 0U };

static uint16_t s_last_cnt[BSP_MOTOR_COUNT];
static float    s_speed_rpm[BSP_MOTOR_COUNT];
static float    s_duty[BSP_MOTOR_COUNT];
static uint8_t  s_drive_inv[BSP_MOTOR_COUNT];
static uint8_t  s_enc_inv[BSP_MOTOR_COUNT];

static uint32_t s_last_cycles;
static uint8_t  s_initialized;

static bool     bsp_motor_is_valid(BSP_MotorId_t id);
static void     bsp_motor_timebase_init(void);
static void     bsp_motor_apply_output(BSP_MotorId_t id);

static bool bsp_motor_is_valid(BSP_MotorId_t id)
{
    return ((uint32_t)id < (uint32_t)BSP_MOTOR_COUNT) ? true : false;
}

static void bsp_motor_timebase_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}


static void bsp_motor_apply_output(BSP_MotorId_t id)
{
    const BSP_MotorHw_t *hw = &s_hw[id];
    float    duty = s_duty[id];
    float    arr  = (float)hw->pwm->Init.Period;
    float    min_pct;
    float    mag_pct;
    uint32_t ccr;
    /* CCR > ARR 就是 100% 占空比，对应 IN1 输出恒高。
     * AT8236 两路输入是独立的半桥控制，IN1 必须常高/常低，不能也打成 PWM：
     * 一旦 IN1 跟着 PWM 变低，每个周期都会出现 IN1=IN2=0 的待机态，
     * 10 kHz 下就是每周期进出一次待机，电机只抖不转（v4 固件踩过的坑）。 */
    uint32_t full = hw->pwm->Init.Period + 1U;

    if (duty > BSP_MOTOR_DUTY_DEADBAND)
    {
        min_pct = BSP_MOTOR_MIN_IN1_HIGH_PCT;
        mag_pct = min_pct + (100.0f - min_pct) * duty;

        /* 正转：IN1 恒高，IN2 = (100 - mag_pct)% 的反相 PWM。
         * IN1 常高时 OUT1 = VM；IN2 占空比 D 时 OUT2 平均 = D·VM，
         * 于是 OUT1-OUT2 = (1-D)·VM，取 D = 100 - mag_pct 才得到 mag_pct% 的正向电压。 */
        ccr = (uint32_t)((100.0f - mag_pct) * arr / 100.0f + 0.5f);

        __HAL_TIM_SET_COMPARE(hw->pwm, hw->ch_in2, ccr);
        __HAL_TIM_SET_COMPARE(hw->pwm, hw->ch_in1, full);
    }
    else if (duty < -BSP_MOTOR_DUTY_DEADBAND)
    {
        min_pct = BSP_MOTOR_MIN_IN1_LOW_PCT;
        mag_pct = min_pct + (100.0f - min_pct) * (-duty);
        ccr = (uint32_t)(mag_pct * arr / 100.0f + 0.5f);

        /* 反转：IN1 恒低，IN2 = mag_pct% 的 PWM。先拉低 IN1，避免切向瞬间两路同时为高 */
        __HAL_TIM_SET_COMPARE(hw->pwm, hw->ch_in1, 0U);
        __HAL_TIM_SET_COMPARE(hw->pwm, hw->ch_in2, ccr);
    }
    else
    {
        /* 停止：两路都低（惰行） */
        __HAL_TIM_SET_COMPARE(hw->pwm, hw->ch_in1, 0U);
        __HAL_TIM_SET_COMPARE(hw->pwm, hw->ch_in2, 0U);
    }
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

    enc.EncoderMode  = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity  = TIM_ICPOLARITY_RISING;
    enc.IC2Polarity  = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter    = 6U;
    enc.IC2Filter    = 6U;

    {
        GPIO_InitTypeDef gpio = {0};

        gpio.Mode  = GPIO_MODE_INPUT;
        gpio.Pull  = GPIO_PULLUP;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;

        gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_8 | GPIO_PIN_9;
        HAL_GPIO_Init(GPIOA, &gpio);

        /* M2 编码器 PB4/PB5，M4 编码器 PB6/PB7 */
        gpio.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
        HAL_GPIO_Init(GPIOB, &gpio);
    }

    for (i = 0U; i < (uint32_t)BSP_MOTOR_COUNT; i++)
    {
        s_last_cnt[i]  = 0U;
        s_speed_rpm[i] = 0.0f;
        s_duty[i]      = 0.0f;
        s_drive_inv[i] = s_drive_inv_default[i];
        s_enc_inv[i]   = s_enc_inv_default[i];

        /* 重新配置为编码器模式并启动计数 */
        (void)HAL_TIM_Encoder_Init(s_hw[i].enc, &enc);
        __HAL_TIM_SET_COUNTER(s_hw[i].enc, 0U);
        (void)HAL_TIM_Encoder_Start(s_hw[i].enc, TIM_CHANNEL_ALL);

        /* 启动双 PWM，初始两路占空比 0（停止） */
        (void)HAL_TIM_PWM_Start(s_hw[i].pwm, s_hw[i].ch_in1);
        (void)HAL_TIM_PWM_Start(s_hw[i].pwm, s_hw[i].ch_in2);
        if (IS_TIM_BREAK_INSTANCE(s_hw[i].pwm->Instance) != RESET)
        {
            __HAL_TIM_MOE_ENABLE(s_hw[i].pwm);   /* TIM8 高级定时器必须开 MOE */
        }
        __HAL_TIM_SET_COMPARE(s_hw[i].pwm, s_hw[i].ch_in1, 0U);
        __HAL_TIM_SET_COMPARE(s_hw[i].pwm, s_hw[i].ch_in2, 0U);
    }

    bsp_motor_timebase_init();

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
}

void BSP_Motor_SetDuty(BSP_MotorId_t id, float duty)
{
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

    s_duty[id] = duty;

    bsp_motor_apply_output(id);
}

float BSP_Motor_GetSpeedRpm(BSP_MotorId_t id)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return 0.0f;
    }

    return s_speed_rpm[id];
}

void BSP_Motor_SetDriveInvert(BSP_MotorId_t id, bool invert)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return;
    }

    s_drive_inv[id] = (invert == true) ? 1U : 0U;
}

void BSP_Motor_SetEncoderInvert(BSP_MotorId_t id, bool invert)
{
    if (bsp_motor_is_valid(id) == false)
    {
        return;
    }

    s_enc_inv[id] = (invert == true) ? 1U : 0U;
}