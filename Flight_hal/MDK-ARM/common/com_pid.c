#include "com_pid.h"
//单次pid计算
void Common_PID_Calculate(PID_struct *pid)
{
  //计算误差
  pid->error = pid->measure - pid->desire;
  //计算积分误差
  pid->integral += pid->error;

  if (pid->error == 0)
 {
    pid->last_error = pid->error;
 }
 
  //计算微分误差
  float derivative = pid->error - pid->last_error;
 //计算pid输出
  pid->output = pid->kp * pid->error + (pid->ki * pid->integral * PID_PERIOD) + (pid->kd * derivative)/PID_PERIOD;

  //更新上一次误差
  pid->last_error = pid->error; 
}

//串级pid计算
void Common_PID_Calculate_chain(PID_struct *out_pid, PID_struct *in_pid)
{
    //先计算外环PID输出
    Common_PID_Calculate(out_pid);
    //将外环的输出作为内环的目标值
    in_pid->desire = out_pid->output;
    //计算内环PID输出
    Common_PID_Calculate(in_pid);
}
//限制速度在最大速度和最小速度之间
int16_t com_limit (int16_t speed, int16_t max_speed, int16_t min_speed)
{
    if(speed > max_speed)
    {
        return max_speed;
    }
    else if(speed < min_speed)
    {
        return min_speed;
    }
    else
    {
        return speed;
    }
}
