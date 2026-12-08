//
// Created by 刘宇翔 on 2026/11/19.
//

#include "bsp_Grayscale.h"
#include "main.h"

int Gray_Check[5];
static int s_turn_count = 0;

static float Weight[5];

static const float s_weight_circle_ls[5] = { 1.2f, 1.0f, 0.0f, -0.33f, -1.0f };
static const float s_weight_circle[5]    = { 3.5f, 1.2f, 0.0f, -1.2f,  -3.5f };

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
    Weight[0] = 4.5f;
    Weight[1] = 2.0f;
    Weight[2] = 0;
    Weight[3] = -2.0f;
    Weight[4] = -4.5f;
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
    int turn_right;
    int turn_left;

    BSP_Gray_ReadMask();

    /* 拐线图案：一侧三路黑、另一侧最外白。
 * 保留"四路黑"的版本是故意的——直角弯（L 形）走到拐角时，
 * 线会先把一侧四路全部盖黑，靠这一条才能认出直角。
 * 横线（T 形/分岔）扫过时也会短暂出现四路黑，那部分由 Task_Update 里的
 * 确认拍数 + "刚见过 ALL 的封锁窗口"来过滤。 */
    turn_right = ((Gray_Check[0] && Gray_Check[1] && Gray_Check[2] && !Gray_Check[3] && !Gray_Check[4]) ||
                  (Gray_Check[0] && Gray_Check[1] && Gray_Check[2] && Gray_Check[3] && !Gray_Check[4]));
    turn_left  = ((!Gray_Check[0] && !Gray_Check[1] && Gray_Check[2] && Gray_Check[3] && Gray_Check[4]) ||
                  (!Gray_Check[0] && Gray_Check[1] && Gray_Check[2] && Gray_Check[3] && Gray_Check[4]));

    if (turn_right) {
        return Gray_TurnRight;
    }
    if (turn_left) {
        return Gray_TurnLeft;
    }
    if (Gray_Check[0]&&Gray_Check[1]&&Gray_Check[2]&&Gray_Check[3]&&Gray_Check[4]) {
        return Gray_ALL;
    }
    return Gray_Straight;
}

GrayCirclePattern_t BSP_Gray_CirclePattern(void) {
    if ((Gray_Check[0] && Gray_Check[2])||(Gray_Check[3]&&Gray_Check[0])||((Gray_Check[4]&&Gray_Check[0]))) {
        return Gray_Circle_Tangent;
    }
    return Gray_Circle_None;
}

/* 中间三路压黑、两端全白。2 号路判汇合点用这个：
 * 汇合处是一个加宽的深色区，但要和直角弯（四路/五路黑）区分开，
 * 所以两端必须还是白的。 */
int BSP_Gray_MidThree(void) {
    return (Gray_Check[1] && Gray_Check[2] && Gray_Check[3] &&
            !Gray_Check[0] && !Gray_Check[4]) ? 1 : 0;
}

int BSP_Gray_OnLine(void) {
    /* 中间黑、两端白 = 线正压在车身中心线上。
     * 转弯过程中旧线会从侧面扫过，图案是 0/1 侧黑或 3/4 侧黑，不会满足这一条。 */
    return (Gray_Check[2] && !Gray_Check[0] && !Gray_Check[4]) ? 1 : 0;
}

int BSP_Gray_AnyBlack(void) {
    for (int i = 0; i < 5; i++) {
        if (Gray_Check[i]) {
            return 1;
        }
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

void BSP_Gray_TurnCountAdd(void) {
    s_turn_count++;
}

int BSP_Gray_TurnCountGet(void) {
    return s_turn_count;
}

void BSP_Gray_TurnCountClear(void) {
    s_turn_count = 0;
}