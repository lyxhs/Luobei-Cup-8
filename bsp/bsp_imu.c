/* BMI088 六轴 IMU 驱动：SPI1（PA5/6/7），CSB1=PA4 加速度计，CSB2=PA3 陀螺仪 */

#include "bsp_imu.h"
#include "main.h"

extern SPI_HandleTypeDef hspi1;

#define ACC_CHIP_ID   0x00u
#define ACC_X_LSB     0x12u
#define ACC_CONF      0x40u
#define ACC_RANGE     0x41u
#define ACC_PWR_CONF  0x7Cu
#define ACC_PWR_CTRL  0x7Du
#define ACC_SOFTRESET 0x7Eu

#define GYR_CHIP_ID   0x00u
#define GYR_RATE_LSB  0x02u
#define GYR_RANGE     0x0Fu
#define GYR_BANDWIDTH 0x10u
#define GYR_SOFTRESET 0x14u
#define GYR_INT_CTRL  0x15u

#define ACC_ID_VALUE  0x1Eu
#define GYR_ID_VALUE  0x0Fu
#define RESET_CMD     0xB6u

#define ACC_LSB_PER_G    5460
#define GYR_DPS_PER_LSB  0.015258789f  /* 1/65.536，对应 ±500°/s */

static uint8_t s_ready = 0U;
static float   s_zero_dps[3] = { 0.0f, 0.0f, 0.0f };

static void cs_acc(uint8_t on) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void cs_gyr(uint8_t on) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void spi_xfer(const uint8_t *tx, uint8_t *rx, uint16_t n) {
    HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)tx, rx, n, 50);
}

static void acc_write(uint8_t reg, uint8_t val) {
    uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val };
    uint8_t rx[2];
    cs_acc(1);
    spi_xfer(tx, rx, 2);
    cs_acc(0);
}

static void acc_read(uint8_t reg, uint8_t *buf, uint8_t n) {
    uint8_t tx[9];
    uint8_t rx[9];
    if (n > 8) { n = 8; }
    tx[0] = (uint8_t)(reg | 0x80u);
    for (uint8_t i = 0; i < n; i++) { tx[1 + i] = 0x00u; }
    cs_acc(1);
    spi_xfer(tx, rx, (uint16_t)(n + 1u));
    cs_acc(0);
    for (uint8_t i = 0; i < n; i++) { buf[i] = rx[1 + i]; }
}

static void gyr_write(uint8_t reg, uint8_t val) {
    uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val };
    uint8_t rx[2];
    cs_gyr(1);
    spi_xfer(tx, rx, 2);
    cs_gyr(0);
}

static void gyr_read(uint8_t reg, uint8_t *buf, uint8_t n) {
    uint8_t tx[9];
    uint8_t rx[9];
    if (n > 8) { n = 8; }
    tx[0] = (uint8_t)(reg | 0x80u);
    for (uint8_t i = 0; i < n; i++) { tx[1 + i] = 0x00u; }
    cs_gyr(1);
    spi_xfer(tx, rx, (uint16_t)(n + 1u));
    cs_gyr(0);
    for (uint8_t i = 0; i < n; i++) { buf[i] = rx[1 + i]; }
}

uint8_t BSP_IMU_Init(void) {
    uint8_t id;

    s_ready = 0U;
    s_zero_dps[0] = 0.0f;
    s_zero_dps[1] = 0.0f;
    s_zero_dps[2] = 0.0f;

    /* 片选空闲必须拉高（CubeMX 上电默认输出低） */
    cs_acc(0);
    cs_gyr(0);
    HAL_Delay(5);

    acc_read(ACC_CHIP_ID, &id, 1);
    if (id != ACC_ID_VALUE) { return 1U; }

    acc_write(ACC_SOFTRESET, RESET_CMD);
    HAL_Delay(50);
    acc_read(ACC_CHIP_ID, &id, 1);
    if (id != ACC_ID_VALUE) { return 2U; }

    acc_write(ACC_PWR_CTRL, 0x04);
    HAL_Delay(5);
    acc_write(ACC_PWR_CONF, 0x00);
    HAL_Delay(5);
    acc_write(ACC_CONF, 0xA9);
    HAL_Delay(5);
    acc_write(ACC_RANGE, 0x01);
    HAL_Delay(5);

    gyr_read(GYR_CHIP_ID, &id, 1);
    if (id != GYR_ID_VALUE) { return 3U; }

    gyr_write(GYR_SOFTRESET, RESET_CMD);
    HAL_Delay(30);
    gyr_read(GYR_CHIP_ID, &id, 1);
    if (id != GYR_ID_VALUE) { return 4U; }

    gyr_write(GYR_RANGE, 0x02);       /* ±500°/s */
    HAL_Delay(2);
    gyr_write(GYR_BANDWIDTH, 0x02);   /* ODR 1000Hz / BW 116Hz */
    HAL_Delay(2);
    gyr_write(GYR_INT_CTRL, 0x80);
    HAL_Delay(50);

    s_ready = 1U;
    return 0U;
}

void BSP_IMU_ZeroGyro(void) {
    ImuData_t s;
    float sum[3] = { 0.0f, 0.0f, 0.0f };
    uint16_t n = 0U;

    if (s_ready == 0U) { return; }
    for (uint16_t i = 0U; i < 200U; i++) {
        s = BSP_IMU_Read();
        if (s.valid != 0U) {
            sum[0] += s.gx_dps;
            sum[1] += s.gy_dps;
            sum[2] += s.gz_dps;
            n++;
        }
        HAL_Delay(2);
    }
    if (n == 0U) { return; }
    s_zero_dps[0] = sum[0] / (float)n;
    s_zero_dps[1] = sum[1] / (float)n;
    s_zero_dps[2] = sum[2] / (float)n;
}

ImuData_t BSP_IMU_Read(void) {
    ImuData_t out;
    uint8_t a[6];
    uint8_t g[6];
    int16_t raw[3];

    out.gx_dps = 0.0f;
    out.gy_dps = 0.0f;
    out.gz_dps = 0.0f;
    out.acc_mg[0] = 0;
    out.acc_mg[1] = 0;
    out.acc_mg[2] = 0;
    out.valid = 0U;

    if (s_ready == 0U) { return out; }

    acc_read(ACC_X_LSB, a, 6);
    gyr_read(GYR_RATE_LSB, g, 6);

    for (uint8_t i = 0U; i < 3U; i++) {
        raw[i] = (int16_t)((uint16_t)a[2 * i] | ((uint16_t)a[2 * i + 1] << 8));
        out.acc_mg[i] = (int16_t)(((int32_t)raw[i] * 1000) / ACC_LSB_PER_G);
    }

    for (uint8_t i = 0U; i < 3U; i++) {
        raw[i] = (int16_t)((uint16_t)g[2 * i] | ((uint16_t)g[2 * i + 1] << 8));
    }
    out.gx_dps = (float)raw[0] * GYR_DPS_PER_LSB - s_zero_dps[0];
    out.gy_dps = (float)raw[1] * GYR_DPS_PER_LSB - s_zero_dps[1];
    out.gz_dps = (float)raw[2] * GYR_DPS_PER_LSB - s_zero_dps[2];
    out.valid = 1U;
    return out;
}

uint8_t BSP_IMU_IsReady(void) {
    return s_ready;
}

ImuId_t BSP_IMU_ReadId(void) {
    ImuId_t out;
    uint8_t a[1] = { 0U };
    uint8_t g[1] = { 0U };
    acc_read(ACC_CHIP_ID, a, 1);
    gyr_read(GYR_CHIP_ID, g, 1);
    out.acc_id = a[0];
    out.gyro_id = g[0];
    return out;
}
