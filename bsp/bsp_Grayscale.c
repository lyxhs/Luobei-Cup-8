//
// Created by 刘宇翔 on 2026/11/19.
//

#include "bsp_Grayscale.h"
#include "main.h"

int Gray_Check[5];
static int s_turn_count = 0;
static uint8_t s_side_mirror = 0U;   /* 1 = 红方：权重表和切点判据都按镜像用 */

static float Weight[5];

static const float s_weight_circle_ls[5] = { 2.0f, 1.6f, 0.0f, -1.2f, -1.0f };
static const float s_weight_circle[5]    = { 6.0f, 4.5f,  0.0f, -1.0f,   -1.0f };
static const float s_weight_circle_after[5]    = { 2.5f, 2.0f,  0.0f, -2.0f,-2.5f };

/* S1~S5 = PB2 / PB1 / PB0 / PC5 / PC4（H4.1~H4.5），下标 0 = 最右 = S1 */
static GPIO_TypeDef * const s_port[5] =
{
    GPIOB, GPIOB, GPIOB, GPIOC, GPIOC
};
static const uint16_t s_pin[5] =
{
    GPIO_PIN_2, GPIO_PIN_1, GPIO_PIN_0, GPIO_PIN_5, GPIO_PIN_4
};

void BSP_Gray_Init(void) {
    Weight[0] = 3.0f;
    Weight[1] = 2.1f;
    Weight[2] = 0;
    Weight[3] = -2.1f;
    Weight[4] = -3.0f;
}

static void BSP_Gray_ReadMask(void) {
    for (int i=0;i<5;i++) {
        if (HAL_GPIO_ReadPin(s_port[i], s_pin[i]) == GPIO_PIN_SET) {
            Gray_Check[i] = 1;
        }else {
            Gray_Check[i] = 0;
        }
    }
}

int BSP_Gray_Choice(void) {
    BSP_Gray_ReadMask();
    if ((Gray_Check[0]&&Gray_Check[1]&&Gray_Check[2]&&!Gray_Check[3]&&!Gray_Check[4]) ||
        (Gray_Check[0]&&Gray_Check[1]&&Gray_Check[2]&&Gray_Check[3]&&!Gray_Check[4])) {
        return Gray_TurnRight;
    }
    if ((!Gray_Check[0]&&!Gray_Check[1]&&Gray_Check[2]&&Gray_Check[3]&&Gray_Check[4]) ||
        (!Gray_Check[0]&&Gray_Check[1]&&Gray_Check[2]&&Gray_Check[3]&&Gray_Check[4])) {
        return Gray_TurnLeft;
    }
    if (Gray_Check[0]&&Gray_Check[1]&&Gray_Check[2]&&Gray_Check[3]&&Gray_Check[4]) {
        return Gray_ALL;
    }
    return Gray_Straight;
}

GrayCirclePattern_t BSP_Gray_CirclePattern(void) {
    /* 切点 = 最外侧探头一定压黑，且中间/另一侧任意一路也压黑。
     * 蓝方（s_side_mirror=0，圆在右）：最外侧 = 下标 0，
     *   条件是 {0&&2}、{3&&0}、{4&&0}（{4&&0} 是实测补的：绕圆稳态是"0、1、4 亮、3 不亮"）。
     * 红方（s_side_mirror=1，圆在左）：整个图案左右镜像，最外侧 = 下标 4，
     *   条件是 {4&&2}、{1&&4}、{0&&4}。
     * 只关心"是不是切点"，所以 Task_Circle_Tick 不用知道方位。 */
    if (s_side_mirror != 0U) {
        if ((Gray_Check[4] && Gray_Check[2]) ||
            (Gray_Check[4] && Gray_Check[1]) ||
            (Gray_Check[4] && Gray_Check[0])) {
            return Gray_Circle_Tangent;
        }
    } else {
        if ((Gray_Check[0] && Gray_Check[2]) ||
            (Gray_Check[0] && Gray_Check[3]) ||
            (Gray_Check[0] && Gray_Check[4])) {
            return Gray_Circle_Tangent;
        }
    }
    return Gray_Circle_None;
}

int BSP_Gray_MidThree(void) {
    if (Gray_Check[1] && Gray_Check[2] && Gray_Check[3]&&!Gray_Check[4]&&!Gray_Check[0]) {
        return 1;
    }
    return 0;
}

float BSP_Gray_Weight(GrayWeightMode_t mode) {
    const float *tbl;
    switch (mode) {
    case Gray_WeightMode_CircleLS: tbl = s_weight_circle_ls;    break;
    case Gray_WeightMode_Circle:   tbl = s_weight_circle;       break;
    case Gray_WeightMode_After:    tbl = s_weight_circle_after; break;
    default:                       tbl = Weight;                break;
    }

    float w = 0;
    int   n = 0;
    for (int i = 0; i < 5; i++) {
        if (Gray_Check[i]) {
            /* 红方（镜像）：把表左右对调，但保持"最右为正、最左为负"的符号约定。
             * 表是按蓝方调的（右偏），直接翻转下标会把符号也翻掉 → 循迹方向反，
             * 所以用 -tbl[4-i]：位置镜像、正负号仍由下标决定。 */
            w += (s_side_mirror != 0U) ? (-tbl[4 - i]) : tbl[i];
            n++;
        }
    }
    if (n <= 0) {
        return 0;
    }
    return w / (float)n;
}

/* 红蓝方切换时由应用层调用：1 = 红方（权重表 + 切点判据都镜像） */
void BSP_Gray_SetWeightMirror(uint8_t on) {
    s_side_mirror = (on != 0U) ? 1U : 0U;
}

void BSP_Gray_TurnCountAdd(void) {
    s_turn_count++;
}

int BSP_Gray_TurnCountGet(void) {
    return s_turn_count;
}

void BSP_Gray_TurnCountClear(void) {
    s_turn_count = 0;
}
