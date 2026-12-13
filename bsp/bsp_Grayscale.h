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
    Gray_WeightMode_Circle   = 2,  /* 真正在圆上：右侧强拉、忽略最左探头 */
    Gray_WeightMode_After    = 3   /* 刚出圈、还没到下一个直角弯：用出圈专用表 */
} GrayWeightMode_t;

/* 圆（相切环）特征：只描述"当前这一拍"的传感器图案。
 *
 * 场地：直线与圆相切。判据是"最外侧探头压黑 + 中间/另一侧任意一路也压黑"：
 *   蓝方（圆在右）：最外侧 = 下标 0，0&2、0&3、0&4 三种都算切点；
 *   红方（圆在左）：最外侧 = 下标 4，4&2、4&1、4&0 三种都算切点。
 * "最外侧 + 另一侧最外"这条是实测加的：绕圆稳态是"0、1、4 亮、3 不亮"，
 * 少了这条永远认不出切点、出不了圈。
 * 方位由 BSP_Gray_SetWeightMirror() 一起设置。 */
typedef enum {
    Gray_Circle_None = 0,   /* 不是切点 */
    Gray_Circle_Tangent     /* 最外侧 + 中间/另一侧一路压黑 = 切点 */
} GrayCirclePattern_t;

void BSP_Gray_Init(void);
int  BSP_Gray_Choice(void);
float BSP_Gray_Weight(GrayWeightMode_t mode);
GrayCirclePattern_t BSP_Gray_CirclePattern(void);

/* 中间 3 路（下标 1/2/3 = S2/S3/S4）压黑：2 号路末尾的分段标记 */
int BSP_Gray_MidThree(void);

/* 红蓝方切换：1 = 红方，0 = 蓝方（默认）。
 * 镜像同时作用于两处：权重表（位置左右对调，符号约定不变）和切点判据（最外侧换成下标 4）。
 * 权重表的正负号约定保持不变（最右为正、最左为负）。 */
void BSP_Gray_SetWeightMirror(uint8_t on);

void BSP_Gray_TurnCountAdd(void);
int  BSP_Gray_TurnCountGet(void);
void BSP_Gray_TurnCountClear(void);

#endif //LUOBEI_CUP_8_BSP_GRAYSCALE_H
