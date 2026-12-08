#ifndef __INT_LED_H__
#define __INT_LED_H__

#include "main.h"

typedef struct
{
    GPIO_TypeDef * port;
    uint16_t pin;
} led_struct;

//打开led灯
void int_led_turn_on(led_struct *led);
//关闭led灯
void int_led_turn_off(led_struct *led);
//反转led灯状态
void int_led_toggle(led_struct *led);
#endif // __INT_LED_H__
