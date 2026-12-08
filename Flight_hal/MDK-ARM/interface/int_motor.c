#include "int_motor.h"

void int_motor_set_speed(motor_struct *motor)
{
if(motor->speed >1000)
{
debug_printf("motor speed is too high, max is 1000\r\n");
return;
}

    
    __HAL_TIM_SET_COMPARE(motor->tim, motor->channel, motor->speed);
}

void int_motor_start(motor_struct *motor)
{   
    __HAL_TIM_SET_COMPARE(motor->tim, motor->channel, 0);
    HAL_TIM_PWM_Start(motor->tim, motor->channel);
}
