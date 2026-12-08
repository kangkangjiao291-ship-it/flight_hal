#include "int_joystick.h"

uint16_t adc_buff[4] = {0};
//初始化ADC摇杆   打开adc
void Int_Joystick_Init(void)
{
  //直接使用HAL函数开启ADC
  HAL_ADC_Start_DMA(&hadc1,(uint32_t *)adc_buff,4);

}

//获取ADC摇杆的值  保存到JOYSTICK_struct结构体中
void Int_Joystick_Get(JOYSTICK_struct *Joystick)
{
    //DMA不依赖于CPU的计算  读取的数据是实时的保存到adc_buff数组中
    // 顺序是自定义的RAN1234  一定要对其
    Joystick->thr = adc_buff[0];
    Joystick->yaw = adc_buff[1];
    Joystick->pit = adc_buff[2];
    Joystick->rol = adc_buff[3];
}
