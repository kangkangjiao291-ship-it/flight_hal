    #ifndef __INT_MOTOR_H__
    #define __INT_MOTOR_H__

    #include "tim.h"
    #include "com_debug.h"

    typedef struct 
    {
        TIM_HandleTypeDef *tim;
        uint16_t channel;
         int16_t speed;
    }motor_struct;
    
    //传入的参数是比较值   最大是1000  默认值是200
    void int_motor_set_speed(motor_struct *motor);

    //启动电机  传入具体的电机结构体
    void int_motor_start(motor_struct *motor);
    
    #endif





