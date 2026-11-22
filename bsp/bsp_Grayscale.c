//
// Created by 刘宇翔 on 2026/11/19.
//

#include "bsp_Grayscale.h"
#include "main.h"

int Gray_Check[5];
float Weight[5];
volatile int record = 0;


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
    return Gray_Straight;
}

float BSP_Gray_Weight(int state) {
    if (state == Gray_Straight) {
        float w = 0;float n = 0;
        for (int i=0;i<5;i++) {
            if (Gray_Check[i]) {
                w += Weight[i];
                n+=1.0f;
            }
        }
        if (n<=0) {
            return 0;
        }
        return w/n;
    }else {
        return 0;
    }
}

void clear(void) {
}