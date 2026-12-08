#ifndef __COM_DEBUG_H
#define __COM_DEBUG_H

#include "usart.h"
#include "stdio.h"
#include "stdarg.h"
#include <string.h>
//日志输出打印非常占用cpu资源，通过比特率计算 打印10字节大概需要1ms左右  非常影响飞机飞行
//所以后续飞机需要正常飞行的时候  需要关闭打印功能

//设置一个日志输出打印开关
#define DEBUG_LOG_ENABLE 1 

#ifdef DEBUG_LOG_ENABLE

//使用宏定义的方式 只打印文件名，不打印路径
#define __FILE_NAME__  (strrchr(__FILE__,'\\')?strrchr(__FILE__,'\\')+ 1 :__FILE__)
#define __FILE_NAME (strrchr(__FILE_NAME__,'/')?strrchr(__FILE_NAME__,'/')+1 :__FILE_NAME__)
//使用宏定义的方式能实现打印日志前 先添加文件名和行号
#define debug_printf(format, ...) printf("[%s:%d]"format,__FILE_NAME,__LINE__, ##__VA_ARGS__)

#else
//如果没有开启日志打印功能  那么就定义一个空的宏  这样就不会打印日志了
#define debug_printf(format, ...) 
#endif //IFDEF
#endif /* __COM_DEBUG_H */
