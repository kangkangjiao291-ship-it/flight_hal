#ifndef __INT_JOYSTICK_H__
#define __INT_JOYSTICK_H__

#include "adc.h"

typedef struct
{
    uint16_t thr;
    uint16_t yaw;
    uint16_t pit;  
    uint16_t rol;
}JOYSTICK_struct;

//初始化ADC摇杆   打开adc
void Int_Joystick_Init(void);

//获取ADC摇杆的值  保存到JOYSTICK_struct结构体中
void Int_Joystick_Get(JOYSTICK_struct *Joystick);

#endif
