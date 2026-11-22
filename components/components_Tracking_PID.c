//
// Created by 刘宇翔 on 2026/11/19.
//

#include "components_Tracking_PID.h"
#include "stdlib.h"

Tracking_PID T_pid;

int count = 0;
int now_toward = 0;
int max_err = 0;

void Tracking_PID_Init(float kp,float ki) {
    T_pid.kp = kp;
    T_pid.ki = ki;
    T_pid.integral = 0;
    T_pid.output_max = 0.5f;
    T_pid.integral_max = 0.3f;
}

float Tracking_PID_Calc(float Target,float measure,float dt) {
    float err = Target-measure;
    T_pid.integral += err * dt * T_pid.ki;
    if (T_pid.integral > T_pid.integral_max) {T_pid.integral = T_pid.integral_max;}
    else if (T_pid.integral < -T_pid.integral_max) {T_pid.integral = -T_pid.integral_max;}
    float output = T_pid.integral+err*T_pid.kp;
    if (output > T_pid.output_max) {output = T_pid.output_max;}
    else if (output < -T_pid.output_max) {output = -T_pid.output_max;}
    return output;
}

void Tracking_PID_Reset(void) {
    T_pid.integral = 0;
}
