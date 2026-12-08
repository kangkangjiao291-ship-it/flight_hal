#ifndef __APP_FREERTOS_TASK__
#define __APP_FREERTOS_TASK__

#include "FreeRTOS.h"
#include "task.h"
#include"com_debug.h"
#include"int_IP5305T.h"
#include"int_SI24R1.h"
#include"App_process_data.h"
#include"App_transmit_data.h"
#include"App_display.h"
//启动freertos任务
void App_freeRTOS_Start(void);

#endif
