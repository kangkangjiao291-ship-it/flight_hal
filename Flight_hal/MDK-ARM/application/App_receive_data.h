#ifndef __APP_RECEIVE_DATA_H__
#define __APP_RECEIVE_DATA_H__

#include  "int_SI24R1.h"
#include  "com_config.h"
#include  "int_VL53L1X.h"

//接收遥控器的数据    解析为结构体

//返回值为0校验通过，为1校验失败
uint8_t App_receive_data(void);

//定义最大重试次数
#define MAX_RETRY_COUNT 10

//处理遥控器链接状态
void App_process_connect_state(uint8_t ret);

//处理飞机的飞行状态
void App_process_flight_status(void);


#endif
