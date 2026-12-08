#include "int_bat_adc.h"
/**
 * @brief 电池电压采集初始化函数  启动ADC
 * 
 */
void int_bat_adc_init(void)
{
    //1.打开ADC使能引脚
    HAL_GPIO_WritePin(BAT_ADC_EN_GPIO_Port, BAT_ADC_EN_Pin, GPIO_PIN_RESET);
    //2.启动ADC
    HAL_ADC_Start(&hadc1);
}
/**
 * @brief 电池电压采集读取函数
 * 
 * @return float 电池电压
 */
float int_bat_adc_read(void)
{
   
    //读取转换结果
    uint32_t adc_value = HAL_ADC_GetValue(&hadc1);
   //计算电压
    float voltage = (adc_value * 3.3 / 4095)*2;
   
    //返回转换结果
    return voltage;
}
