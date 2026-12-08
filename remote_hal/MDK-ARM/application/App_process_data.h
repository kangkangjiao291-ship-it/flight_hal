#ifndef __APP_PROCESS_DATA_H__
#define __APP_PROCESS_DATA_H__

#include "int_joystick.h"
#include "int_key.h"
#include "com_tool.h"
#include "com_debug.h"
typedef struct
{
    uint16_t thr;
    uint16_t yaw;
    uint16_t pit;
    uint16_t rol;
    uint8_t shutdown;//1:关闭 0:开启
    uint8_t fix_height;//1:切换固定高度和不固定高度   0：不切换


} Remote_data;



//处理按键任务
void App_Process_Key_data(void);

//处理摇杆任务       修正极性相位和标准值
void App_Process_Joystick_data(void);
#endif
