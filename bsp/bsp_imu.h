#ifndef BSP_BSP_IMU_H
#define BSP_BSP_IMU_H

#include <stdint.h>

/* BMI088 六轴 IMU 数据（陀螺仪 Z 轴用于转弯角度闭环） */
typedef struct {
    float gx_dps;        /* X 轴角速度，度/秒 */
    float gy_dps;        /* Y 轴角速度，度/秒 */
    float gz_dps;        /* Z 轴角速度，度/秒（已减零偏，转弯用） */
    int16_t acc_mg[3];   /* 加速度 x/y/z，毫 g */
    uint8_t valid;       /* 1 = 本次读数有效 */
} ImuData_t;

/* BMI088 CHIP_ID，自检用 */
typedef struct {
    uint8_t acc_id;      /* 加速度计，正常 0x1E */
    uint8_t gyro_id;     /* 陀螺仪，正常 0x0F */
} ImuId_t;

/* 初始化 SPI1 双片选并自检 CHIP_ID，上电调一次。返回 0 成功，其它为错误码 */
uint8_t BSP_IMU_Init(void);

/* 静止时采 200 次求陀螺零偏，上电后车静止时调一次 */
void BSP_IMU_ZeroGyro(void);

/* 读一帧 IMU 数据，返回结构体 */
ImuData_t BSP_IMU_Read(void);

/* 1 = IMU 可用 */
uint8_t BSP_IMU_IsReady(void);

/* 供调试：读加速度计/陀螺仪 CHIP_ID */
ImuId_t BSP_IMU_ReadId(void);

#endif /* BSP_BSP_IMU_H */
