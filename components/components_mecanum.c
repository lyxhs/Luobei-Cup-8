/**
  ******************************************************************************
  * @file    components_mecanum.c
  * @brief   四轮麦克纳姆轮运动学解算实现
  * @details
  *   零 HAL 依赖，只做纯数学运算，方便在 PC 上单独验证。
  ******************************************************************************
  */

#include "components_mecanum.h"

#include <stddef.h>

#define MECANUM_PI      (3.14159265f)

static Mecanum_Geometry_t s_geometry;
static bool               s_ready = false;

/**
  * @brief  检查几何参数是否合法。
  * @param  geometry 待检查的参数
  * @retval true 合法；false 非法
  */
static bool Mecanum_IsGeometryValid(const Mecanum_Geometry_t *geometry)
{
    if (geometry == NULL)
    {
        return false;
    }
    if (!(geometry->wheel_radius_m > 0.0f))
    {
        return false;
    }
    if (geometry->half_wheelbase_m < 0.0f)
    {
        return false;
    }
    if (geometry->half_track_m < 0.0f)
    {
        return false;
    }
    if ((geometry->half_wheelbase_m + geometry->half_track_m) <= 0.0f)
    {
        return false;
    }

    return true;
}

/**
  * @brief  写入几何参数。参数非法时保持原有配置，不影响正在运行的控制。
  */
static bool Mecanum_SetGeometry(float wheel_radius_m, float half_wheelbase_m, float half_track_m)
{
    Mecanum_Geometry_t geometry;

    geometry.wheel_radius_m   = wheel_radius_m;
    geometry.half_wheelbase_m = half_wheelbase_m;
    geometry.half_track_m     = half_track_m;

    if (Mecanum_IsGeometryValid(&geometry) == false)
    {
        return false;
    }

    s_geometry = geometry;
    s_ready    = true;

    return true;
}

bool Mecanum_Init(float wheel_radius_m, float half_wheelbase_m, float half_track_m)
{
    s_ready = false;

    return Mecanum_SetGeometry(wheel_radius_m, half_wheelbase_m, half_track_m);
}

/**
  * @brief  逆解：车体速度 -> 四轮目标转速，不做限幅。
  */
static bool Mecanum_Inverse(float vx, float vy, float omega,
                            float wheel_rpm[MECANUM_WHEEL_COUNT])
{
    float k;
    float rpm_per_mps;

    if ((s_ready == false) || (wheel_rpm == NULL))
    {
        return false;
    }

    k           = s_geometry.half_wheelbase_m + s_geometry.half_track_m;
    rpm_per_mps = 60.0f / (2.0f * MECANUM_PI * s_geometry.wheel_radius_m);

    wheel_rpm[MECANUM_WHEEL_FL] = (vx - vy - k * omega) * rpm_per_mps;
    wheel_rpm[MECANUM_WHEEL_FR] = (vx + vy + k * omega) * rpm_per_mps;
    wheel_rpm[MECANUM_WHEEL_RR] = (vx - vy + k * omega) * rpm_per_mps;
    wheel_rpm[MECANUM_WHEEL_RL] = (vx + vy - k * omega) * rpm_per_mps;

    return true;
}

bool Mecanum_InverseLimited(float vx, float vy, float omega, float max_rpm,
                            float wheel_rpm[MECANUM_WHEEL_COUNT])
{
    float peak = 0.0f;
    int   i;

    if (!(max_rpm > 0.0f))
    {
        return false;
    }
    if (Mecanum_Inverse(vx, vy, omega, wheel_rpm) == false)
    {
        return false;
    }

    for (i = 0; i < MECANUM_WHEEL_COUNT; i++)
    {
        float magnitude = (wheel_rpm[i] >= 0.0f) ? wheel_rpm[i] : -wheel_rpm[i];
        if (magnitude > peak)
        {
            peak = magnitude;
        }
    }

    /* 等比缩放，保持运动方向不变 */
    if (peak > max_rpm)
    {
        float scale = max_rpm / peak;

        for (i = 0; i < MECANUM_WHEEL_COUNT; i++)
        {
            wheel_rpm[i] *= scale;
        }
    }

    return true;
}