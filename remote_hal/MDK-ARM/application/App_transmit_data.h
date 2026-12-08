#ifndef __APP_TRANSMIT_DATA__
#define __APP_TRANSMIT_DATA__

#include"int_SI24R1.h"
#include"App_process_data.h"
#include"FreeRTOS.h"
#include"task.h"
//将遥控器的数据打包发送到飞机SI24R1模块
void App_Transmit_data(void);
//定义帧头校验的值
#define FRAME_HEAD_CHECK_1 'J'
#define FRAME_HEAD_CHECK_2 'h'
#define FRAME_HEAD_CHECK_3 'K'

#endif
