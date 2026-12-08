#ifndef __INT_KEY_H__
#define __INT_KEY_H__

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
//定义一个按键的枚举
typedef enum 
{
	KEY_NONE = 0,
    KEY_UP = 1,
    KEY_DOWN = 2,
    KEY_LEFT = 3,
    KEY_RIGHT = 4,
    KEY_LEFT_X = 5,
    KEY_RIGHT_X = 6,
    KEY_RIGHT_X_LONG = 7,
}KEY_type;

//获取当前按键是否被按下
KEY_type Int_Key_Get(void);



#endif // __INT_KEY_H__