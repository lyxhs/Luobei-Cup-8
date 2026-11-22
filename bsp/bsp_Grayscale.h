//
// Created by 刘宇翔 on 2026/11/19.
//

#ifndef LUOBEI_CUP_8_BSP_GRAYSCALE_H
#define LUOBEI_CUP_8_BSP_GRAYSCALE_H

extern int Gray_Check[5];
extern float Weight[5];

#endif //LUOBEI_CUP_8_BSP_GRAYSCALE_H

#define Gray_Straight 1
#define Gray_TurnRight 2
#define Gray_TurnLeft 3

void BSP_Gray_Init(void);
void BSP_Gray_ReadMask(void);
int BSP_Gray_Choice(void);
float BSP_Gray_Weight(int state);
void clear(void);
