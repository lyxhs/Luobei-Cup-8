//
// Created by 刘宇翔 on 2026/11/19.
//

#include "bsp_Grayscale.h"
#include "main.h"

int Gray_Check[5];
float Weight[5];
volatile int record = 0;
static int s_turn_count = 0;

static const float s_weight_circle_ls[5] = { 2.0f, 1.0f, 0.0f, -0.33f, -1.0f };
static const float s_weight_circle[5]    = { 5.0f, 1.0f,  0.0f, -1.0f,   -1.0f };

static GPIO_TypeDef * const s_port[5] =
{
    GPIOB, GPIOB, GPIOC, GPIOC, GPIOA
};
static const uint16_t s_pin[5] =
{
    GPIO_PIN_1, GPIO_PIN_0, GPIO_PIN_5, GPIO_PIN_4, GPIO_PIN_4
};

void BSP_Gray_Init(void) {
    Weight[0] = 3.0f;
    Weight[1] = 1.0f;
    Weight[2] = 0;
    Weight[3] = -1.0f;
    Weight[4] = -3.0f;
}

void BSP_Gray_ReadMask(void) {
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

/* 圆特征分类：只读本拍掩码（由 BSP_Gray_Choice / BSP_Gray_ReadMask 更新），
 * 自己不再读 GPIO，保证同一拍里两个函数看到的是同一份数据。
 * 判据只有一条：最右 + 中间同时压黑 = 切点。 */
GrayCirclePattern_t BSP_Gray_CirclePattern(void) {
    if ((Gray_Check[0] && Gray_Check[2])||(Gray_Check[3]&&Gray_Check[0])) {
        return Gray_Circle_Tangent;
    }
    return Gray_Circle_None;
}
/* 中间 3 路（S1/S2/S3）压黑：2 号路末尾的分段标记 */
int BSP_Gray_MidThree(void) {
    if (Gray_Check[1] && Gray_Check[2] && Gray_Check[3]) {
        return 1;
    }
    return 0;
}

float BSP_Gray_Weight(GrayWeightMode_t mode) {
    const float *tbl;
    switch (mode) {
    case Gray_WeightMode_CircleLS: tbl = s_weight_circle_ls; break;
    case Gray_WeightMode_Circle:   tbl = s_weight_circle;    break;
    default:                       tbl = Weight;             break;
    }

    float w = 0;
    int   n = 0;
    for (int i = 0; i < 5; i++) {
        if (Gray_Check[i]) {
            w += tbl[i];
            n++;
        }
    }
    if (n <= 0) {
        return 0;
    }
    return w / (float)n;
}

void clear(void) {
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