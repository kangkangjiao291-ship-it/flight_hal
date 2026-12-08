#ifndef __INT_BAT_ADC_H__
#define __INT_BAT_ADC_H__

#include "adc.h"
/**
 * @brief 电池电压采集初始化函数  启动ADC
 * 
 */
void int_bat_adc_init(void);
/**
 * @brief 电池电压采集读取函数
 * 
 * @return float 电池电压
 */
float int_bat_adc_read(void);


#endif // __INT_BAT_ADC_H__