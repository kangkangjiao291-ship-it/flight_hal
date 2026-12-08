#ifndef __APP_FREERTOS_TASK__
#define __APP_FREERTOS_TASK__

#include "FreeRTOS.h"
#include "task.h"
#include"com_debug.h"
#include"int_ip5305t.h"
#include"int_motor.h"
#include"int_led.h"
#include"mpu6050.h"
#include"com_config.h"
#include"int_SI24R1.h"
#include"App_receive_data.h"
#include"App_flight.h"
#include"int_bat_adc.h"
//启动freertos任务
void App_freeRTOS_Start(void);

#endif
