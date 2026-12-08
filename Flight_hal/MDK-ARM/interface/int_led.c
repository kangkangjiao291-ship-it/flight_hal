#include "int_led.h"
//打开led灯
void int_led_turn_on(led_struct *led)
{
    //修改led灯的引脚状态为低电平，即打开led灯
    HAL_GPIO_WritePin(led->port, led->pin, GPIO_PIN_RESET);
}
//关闭led灯
void int_led_turn_off(led_struct *led)
{
    //修改led灯的引脚状态为高电平，即关闭led灯
    HAL_GPIO_WritePin(led->port, led->pin, GPIO_PIN_SET);
}
//反转led灯状态
void int_led_toggle(led_struct *led)
{
    //反转led灯的引脚状态
    HAL_GPIO_TogglePin(led->port, led->pin);
}