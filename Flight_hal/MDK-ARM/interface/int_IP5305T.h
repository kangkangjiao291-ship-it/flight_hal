#ifndef __INT_IP5305T_H__
#define __INT_IP5305T_H__
    #include "main.h"   
    #include"FreeRTOS.h"
    #include"task.h"
    // 电源管理任务  周期10s启动一次电源避免自动关机
   void Int_IP5305T_start(void);

   // 关闭电源
   void Int_IP5305T_shutdown(void);

#endif // __INT_IP5305T_H__
