//
// Created by KoiAppler on 2026/11/13.
// 数字滤波组件
//
// 提供三种工具，对应用处以下：
//   LPF  一阶低通 —— 编码器测速、IMU原始值（连续型噪声，追求平滑）
//   MAF  滑动平均 —— 灰度、ADC（慢变量、脉冲型噪声，延迟固定易补偿）
//   Clamp/Deadband —— 通用限幅与死区，供其他模块复用
//

#ifndef COMPONENTS_FILTER_H
#define COMPONENTS_FILTER_H

/* ==== 一阶低通 LPF ====
 * 差分方程：y[k] = y[k-1] + alpha * (x[k] - y[k-1])
 * 与一阶RC电路等价，alpha 由截止频率和采样率唯一确定：
 *     alpha = 1 - exp(-2*pi*fc/fs)
 *
 * 一些选型经验：
 *   fc 高会使平滑变弱、相位滞后小；fc 低会使平滑变强、滞后大。
 *   所以速度环里 fc 建议取控制频率的 1/20 ~ 1/50（即1kHz中的20~50Hz）。
 */
typedef struct {
    float alpha;      // 滤波系数，由 LPF_Init 计算，不需要自己填
    float y;          // 上一拍输出（内部状态）
    unsigned char inited; // 首拍标记：未初始化时直接赋初值，避免从0慢慢爬
} LPF_t;

/**
 * @brief 按截止频率初始化低通
 * @param fc_hz 截止频率（-3dB Hz）
 * @param fs_hz 采样/调用频率，单位Hz（速度环1kHz就填1000）
 */
void  LPF_Init(LPF_t *f, float fc_hz, float fs_hz);

/** @brief 随机输入一个样本，返回滤波值 */
float LPF_Update(LPF_t *f, float x);

/** @brief 清空状态（换目标/重新上电时调用） */
void  LPF_Reset(LPF_t *f);

/* ==== 滑动平均 MAF ====
 * 固定窗口算术平均，对脉冲型噪声（偶发跳变）效果好于低通，
 * 代价是固定 (N-1)/2 拍的群延迟，且需要 N 个 float 的内存。
 * 窗口越大越平滑、延迟越大；灰度循迹用 3~5 即可。
 */
#define MAF_MAX_WIN 16

typedef struct {
    float buf[MAF_MAX_WIN];
    unsigned char win;    // 实际窗口长度，<= MAF_MAX_WIN
    unsigned char idx;    // 下一个写入位置
    unsigned char count;  // 已填充样本数（未满时按实际数量平均，避免"从0起步"）
    float sum;            // 运行和，避免每次重复累加
} MAF_t;

/**
 * @brief 初始化滑动平均
 * @param win 窗口长度，1~MAF_MAX_WIN（超出会被截断）
 */
void  MAF_Init(MAF_t *m, unsigned char win);

/** @brief 喂一个样本，返回窗口内平均值 */
float MAF_Update(MAF_t *m, float x);

/** @brief 清空状态 */
void  MAF_Reset(MAF_t *m);

/* ==== 通用工具 ==== */

/** @brief 限幅：把 x 钳在 [lo, hi] */
static inline float Clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

/**
 * @brief 死区：|x| 小于 th 时输出0，否则原样输出
 * 用途：电机小占空比不转（静摩擦），可用它把PID输出里"没用的小值"清掉
 */
static inline float Deadbandf(float x, float th)
{
    if (x >  th) return x;
    if (x < -th) return x;
    return 0.0f;
}

#endif //COMPONENTS_FILTER_H
