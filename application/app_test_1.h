//
// Created by 刘宇翔 on 2026/11/12.
//

#ifndef LUOBEI_CUP_8_APP_TEST_1_H
#define LUOBEI_CUP_8_APP_TEST_1_H

#endif //LUOBEI_CUP_8_APP_TEST_1_H

/**
 * @brief  电机初始化
 */
void Motor_Init(void);

void Motor_Test(void);

void PID_test(void);

void Motor_Get_Speed(int id);

void Mecanum(float x,float y,float turn);

/**
 * @brief  循迹/转弯链路（components_Task 状态机）。
 *         灰度标定完成后，把 Motor_Test() 里的 PID_test() 换成本函数。
 */
void Task_test(void);