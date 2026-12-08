//
// Created by 刘宇翔 on 2026/11/19.
//

#ifndef LUOBEI_CUP_8_BSP_GRAYSCALE_H
#define LUOBEI_CUP_8_BSP_GRAYSCALE_H

#include <stdint.h>

/* 5 路探头的上一次读数（0=白 1=黑），下标 0=最右 … 4=最左 */
extern int Gray_Check[5];

#define Gray_Straight     1
#define Gray_TurnRight    2
#define Gray_TurnLeft     3
#define Gray_ALL          4

/* BSP_Gray_Weight 的加权模式 */
typedef enum {
    Gray_WeightMode_Straight = 0,  /* 正常循迹：用内部 Weight[] 表 */
    Gray_WeightMode_CircleLS = 1,  /* 第一次"分开"之后、过渡弧上：软表，不猛拉 */
    Gray_WeightMode_Circle   = 2   /* 真正在圆上：右侧强拉、忽略最左探头 */
} GrayWeightMode_t;

/* 圆（相切环）特征：只描述"当前这一拍"的传感器图案。
 *
 * 场地：直线与圆相切。车在切点时，最右探头压在圆上、中间探头压在直线上，
 * 所以"右侧 + 中间同时压黑"就是切点，一次入圈、一次出圈，共出现两次。
 * 沿着圆形走的时候只有一条黑线，不会出现这个图案，所以不用做任何时间窗。
 *
 * 注意：不要求 S1 为白。线宽一点时 S1 也会被盖黑，只要 S0 和 S2 同时黑就算，
 *       这样角度稍有偏差也不会漏检。 */
typedef enum {
    Gray_Circle_None = 0,   /* 不是切点 */
    Gray_Circle_Tangent     /* 右侧 + 中间同时压黑 = 切点 */
} GrayCirclePattern_t;

void BSP_Gray_Init(void);
int  BSP_Gray_Choice(void);
float BSP_Gray_Weight(GrayWeightMode_t mode);
GrayCirclePattern_t BSP_Gray_CirclePattern(void);

/* 中间三路（下标 1/2/3）压黑、两端全白。2 号路判汇合点用这个：
 * 两端必须白，才能和直角弯的四路/五路黑区分开。 */
int BSP_Gray_MidThree(void);

/* 1 = 车正压在线中央（只有中间探头黑、两端白）。
 * 转弯用它当"已经转到新线上"的判据：与"全白丢线"能明确区分开。 */
int BSP_Gray_OnLine(void);

/* 1 = 至少有一路压黑（没丢线） */
int BSP_Gray_AnyBlack(void);

void BSP_Gray_TurnCountAdd(void);
int  BSP_Gray_TurnCountGet(void);
void BSP_Gray_TurnCountClear(void);

#endif //LUOBEI_CUP_8_BSP_GRAYSCALE_H