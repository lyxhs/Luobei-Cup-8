//
// Created by KoiAppler on 2026/11/13.
// 数字滤波组件实现。纯C、零HAL依赖、不依赖libm（见 LPF_Init 的说明）。
//

#include "components_filter.h"

/* ==== 一阶低通 LPF ==== */

/**
 * @brief 按截止频率初始化低通
 *
 * alpha 的严格公式是 alpha = 1 - exp(-x)，x = 2*pi*fc/fs。
 * 这里用等价的有理近似：alpha = x / (1 + x/2 + x^2/12)
 *   理由1：x<1 时误差 <0.1%（fc=25Hz/fs=1kHz 时精确值0.14535，本式0.14530）
 *   理由2：不引入 expf，避免固件还要链 libm（-lm），也省掉几百字节FLASH
 * 注意 x 很大时（fc 接近 fs）近似变差，实际工程里 fc 远小于 fs，没问题。
 */
void LPF_Init(LPF_t *f, float fc_hz, float fs_hz)
{
    if (f == 0) return;

    if (fc_hz <= 0.0f || fs_hz <= 0.0f)
    {
        f->alpha = 1.0f;      // 参数非法：退化成"不滤波"
    }
    else
    {
        float x = 6.2831853f * fc_hz / fs_hz;
        f->alpha = x / (1.0f + 0.5f * x + x * x / 12.0f);
        if (f->alpha > 1.0f) f->alpha = 1.0f;
    }
    LPF_Reset(f);
}

/**
 * @brief 喂一个样本，返回滤波值
 * 首拍直接把输出赋成输入：否则 y 从0爬升，会凭空产生一个"启动延迟"，
 * 在阶跃响应曲线上表现为前几十毫秒像没反应，极易被误判成PID有问题。
 */
float LPF_Update(LPF_t *f, float x)
{
    if (f == 0) return x;

    if (!f->inited)
    {
        f->y = x;
        f->inited = 1;
        return f->y;
    }
    f->y += f->alpha * (x - f->y);
    return f->y;
}

void LPF_Reset(LPF_t *f)
{
    if (f == 0) return;
    f->y = 0.0f;
    f->inited = 0;
}

/* ==== 滑动平均 MAF ==== */

void MAF_Init(MAF_t *m, unsigned char win)
{
    if (m == 0) return;

    if (win < 1) win = 1;
    if (win > MAF_MAX_WIN) win = MAF_MAX_WIN;
    m->win = win;

    for (unsigned char i = 0; i < MAF_MAX_WIN; i++) m->buf[i] = 0.0f;
    MAF_Reset(m);
}

/**
 * @brief 喂一个样本，返回窗口内平均值
 * 用"运行和"避免每拍累加N次；缓冲未满时不减旧值（还没写过），
 * 并且按实际样本数 count 求平均，避免窗口未满时被0稀释、输出偏小。
 */
float MAF_Update(MAF_t *m, float x)
{
    if (m == 0) return x;

    if (m->count < m->win)
    {
        m->buf[m->idx] = x;
        m->sum += x;
        m->count++;
    }
    else
    {
        m->sum -= m->buf[m->idx];   // 减掉即将被覆盖的最后的样本
        m->buf[m->idx] = x;
        m->sum += x;
    }
    m->idx = (unsigned char)((m->idx + 1u) % m->win);

    return m->sum / (float)m->count;
}

void MAF_Reset(MAF_t *m)
{
    if (m == 0) return;
    m->idx   = 0;
    m->count = 0;
    m->sum   = 0.0f;
}
