#include "App_freertos_task .h"



//电源管理任务
void power_task (void*args);
#define POWER_TASK_STACK_SIZE 128
#define POWER_TASK_PRIORITY 4
TaskHandle_t power_task_handle;

#define POWER_TASK_PERIOD 10000//任务周期  10s

//通讯任务
void com_task (void*args);
#define COM_TASK_STACK_SIZE 128
#define COM_TASK_PRIORITY 3
TaskHandle_t com_task_handle;

#define COM_TASK_PERIOD 10//任务周期  10ms
//按键任务
void key_task (void*args);
#define KEY_TASK_STACK_SIZE 128
#define KEY_TASK_PRIORITY 2
TaskHandle_t key_task_handle;

#define KEY_TASK_PERIOD 20//任务周期  20ms 
//摇杆任务
void joystick_task (void*args);
#define JOYSTICK_TASK_STACK_SIZE 128
#define JOYSTICK_TASK_PRIORITY 2
TaskHandle_t joystick_task_handle;

#define JOYSTICK_TASK_PERIOD 20//任务周期  20ms 

//屏幕任务
void oled_task (void*args);
#define OLED_TASK_STACK_SIZE 128
#define OLED_TASK_PRIORITY 1
TaskHandle_t oled_task_handle;

#define OLED_TASK_PERIOD 200//任务周期  200ms
//启动freertos任务
void App_freeRTOS_Start(void) 
{
    // 1.创建电池管理任务
    xTaskCreate(power_task, "power_task", POWER_TASK_STACK_SIZE, NULL, POWER_TASK_PRIORITY, &power_task_handle);
    // 2.创建通讯任务
    xTaskCreate(com_task, "com_task", COM_TASK_STACK_SIZE, NULL, COM_TASK_PRIORITY, &com_task_handle);
    // 3.创建按键任务
    xTaskCreate(key_task, "key_task", KEY_TASK_STACK_SIZE, NULL, KEY_TASK_PRIORITY, &key_task_handle);
    // 4.创建摇杆任务
    xTaskCreate(joystick_task, "joystick_task", JOYSTICK_TASK_STACK_SIZE, NULL, JOYSTICK_TASK_PRIORITY, &joystick_task_handle);
    // 5.创建屏幕任务
    xTaskCreate(oled_task, "oled_task", OLED_TASK_STACK_SIZE, NULL, OLED_TASK_PRIORITY, &oled_task_handle);
    // 6.创建启动调度器
    vTaskStartScheduler();
}
//电源管理任务
void power_task (void*args)
{
  //获取当前的基准时间
  TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
      
        // 电源管理任务 每10s启动一次电源避免自动关机
        vTaskDelayUntil(&xLastWakeTime, POWER_TASK_PERIOD);
        //调用电源管理函数，启动电源
        Int_IP5305T_start();
    }
  
}
//摇杆任务
void joystick_task (void*args)
{
 //获取当前的基准时间
  TickType_t xLastWakeTime = xTaskGetTickCount();
  //初始化ADC摇杆
  Int_Joystick_Init();
  
  while (1)
    {
      //调用摇杆处理函数
      App_Process_Joystick_data();

        // 摇杆任务 每20ms执行一次
      vTaskDelayUntil(&xLastWakeTime, JOYSTICK_TASK_PERIOD);
        
    }
  
}


//按键任务
void key_task (void*args)
{
 //获取当前的基准时间
  TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
      //调用按键处理函数
      App_Process_Key_data();

        // 按键任务 每20ms执行一次
        vTaskDelayUntil(&xLastWakeTime, KEY_TASK_PERIOD);
       
    }


}







//通讯任务
uint8_t com_buff[TX_PLOAD_WIDTH]={0};//发送数据缓冲区
void com_task (void*args)
{
  
    while (1)
    {
         //调用通讯函数（SI24R1_接口），处理发送数据，发送到飞机SI24R1模块
        App_Transmit_data();
        // 通讯任务 每6ms执行一次
        vTaskDelay(COM_TASK_PERIOD);
        
    }
  
}    

void oled_task (void*args)
{
  //获取当前的基准时间
  TickType_t xLastWakeTime = xTaskGetTickCount();
  //初始化OLED显示
  App_Display_init();
  //循环执行OLED显示
    while (1)
    {
        //调用OLED显示函数，处理显示数据，显示到OLED屏幕
        App_Display_show();
        // 屏幕任务 每200ms执行一次
        vTaskDelayUntil(&xLastWakeTime, OLED_TASK_PERIOD);
         
    }
  
}

