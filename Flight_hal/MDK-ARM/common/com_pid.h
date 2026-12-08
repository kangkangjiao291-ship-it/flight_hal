#ifndef __COM_PID__
#define __COM_PID__

#define PID_PERIOD 0.006    //采样周期 (单位s)
#include "main.h"
//PID结构体
typedef struct
{
    float kp;
    float ki;
    float kd;
    float error;
    float last_error;
    float integral;//积分累计误差
    float output;
    float desire;//目标值
    float measure;//测量值
} PID_struct;

//单次pid计算
void Common_PID_Calculate(PID_struct *pid);

//串级pid计算
void Common_PID_Calculate_chain(PID_struct *out_pid, PID_struct *in_pid);
//限制速度在最大速度和最小速度之间
int16_t com_limit (int16_t speed, int16_t max_speed, int16_t min_speed);

#endif
