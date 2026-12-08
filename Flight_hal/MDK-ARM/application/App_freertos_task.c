#include "App_freertos_task .h"

//内存管理 始终使用一个结构体，不断循环使用内存，避免内存泄漏

//定义led结构体
led_struct left_top_led = {.port = LED1_GPIO_Port, .pin = LED1_Pin}; //定义led结构体，使用GPIOB的引脚0
led_struct right_top_led = {.port = LED2_GPIO_Port, .pin = LED2_Pin}; //定义led结构体，使用GPIOB的引脚1
led_struct right_bottom_led = {.port = LED3_GPIO_Port, .pin = LED3_Pin}; //定义led结构体，使用GPIOB的引脚2
led_struct left_bottom_led = {.port = LED4_GPIO_Port, .pin = LED4_Pin}; //定义led结构体，使用GPIOB的引脚3


//电源管理任务
void power_task (void*args);
#define POWER_TASK_STACK_SIZE 128
#define POWER_TASK_PRIORITY 4
TaskHandle_t power_task_handle;
#define POWER_TASK_PERIOD 10000 // 10s//定义任务的周期

//电机任务
void motor_task (void*args);
#define MOTOR_TASK_STACK_SIZE 128
#define MOTOR_TASK_PRIORITY 3
TaskHandle_t motor_task_handle;
#define MOTOR_TASK_PERIOD 6 // 6ms//定义任务的周期

//led任务
void led_task (void*args);
#define LED_TASK_STACK_SIZE 128
#define LED_TASK_PRIORITY 1
TaskHandle_t led_task_handle;
#define LED_TASK_PERIOD 100 // 100ms//定义任务的周期

//通讯任务
void com_task (void*args);
#define COM_TASK_STACK_SIZE 128
#define COM_TASK_PRIORITY 4
TaskHandle_t com_task_handle;

#define COM_TASK_PERIOD 10//任务周期  10ms

//表示当前遥控链接状态
volatile REMOTE_STATUS remote_status = REMOTE_DISCONNECTED;

//表示当前飞行状态
volatile FLIGHT_STATUS flight_status = idle;

//按下定高的飞行高度
uint16_t fix_height = 0;

//电池电压   数组保存
uint8_t voltage_back_buff[TX_PLOAD_WIDTH]={0};

//扩展获取接收的遥控数据
 Remote_data remote_data = {.thr = 0, .yaw =500, .pit = 500, .rol = 500, .shutdown = 0, .fix_height = 0};



//启动freertos任务
void App_freeRTOS_Start(void) 
{
    // 1.创建任务
    xTaskCreate(power_task, "power_task", POWER_TASK_STACK_SIZE, NULL, POWER_TASK_PRIORITY, &power_task_handle);
    //2.创建电机飞行控制任务
    xTaskCreate(motor_task, "motor_task", MOTOR_TASK_STACK_SIZE, NULL, MOTOR_TASK_PRIORITY, &motor_task_handle);
    //3.创建led任务
    xTaskCreate(led_task, "led_task", LED_TASK_STACK_SIZE, NULL, LED_TASK_PRIORITY, &led_task_handle);
    //4.创建通讯任务
    xTaskCreate(com_task, "com_task", COM_TASK_STACK_SIZE, NULL, COM_TASK_PRIORITY, &com_task_handle);
    //5.启动调度器
    vTaskStartScheduler();
}

void power_task (void*args)
{
  //获取当前的基准时间
  TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
       // 电源管理任务 每10s启动一次电源避免自动关机
       // vTaskDelayUntil(&xLastWakeTime, POWER_TASK_PERIOD);
        //调用电源管理函数，启动电源
       // Int_IP5305T_start();

       //使用直接任务通知的方式实现10s启动一次电源避免自动关机
       //一直等待任务通知  直到有任务通知res=1  或者  超时res=0
       uint32_t res = ulTaskNotifyTake( pdTRUE, POWER_TASK_PERIOD);
       if(res != 0)
       {
        //有任务通知  执行关机
        Int_IP5305T_shutdown();
       }
       else
       {
        //无任务通知  执行启动
        Int_IP5305T_start();
       }
    }
  }
  void motor_task (void*args)
  {
    //获取当前的基准时间
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint8_t count = 0;
    App_flight_init();
      while (1)
      {
       //1.根据MPU6050数据计算获取欧拉角
       App_flight_get_euler_angle();
       //2.根据欧拉角计算pid值
       App_flight_pid_process();

       //3，判断定高
       if(flight_status== FIX_height )
       {
          count++;//计数器加1
          if(count >= 4)
          {
             //执行定高相关的操作
             App_flight_fix_height_PID();
             count = 0;//计数器清零
          }
       }


       //3.根据pid值计算电机的速度
       App_flight_motor_process();
       //电机任务 每6ms执行一次
       //打印激光测距仪的距离值
       uint16_t distance = int_VL53L1X_GetDistance();
       //debug_printf("Distance:%d\n", distance);
        vTaskDelayUntil(&xLastWakeTime, MOTOR_TASK_PERIOD);
       
      }
    }
    void led_task (void*args)
    {
      //获取当前的基准时间
      TickType_t xLastWakeTime = xTaskGetTickCount();
      uint8_t COUNT = 0;//定义一个计数器，用于记录led任务执行的次数
        while (1)
        {
          COUNT++;//计数器加1
          //前两个灯表示链接状态
         //1判断当前的链接状态
         if(remote_status == REMOTE_CONNECTED)
         {
          //点亮前两个灯
          int_led_turn_on(&left_top_led);
          int_led_turn_on(&right_top_led);
         }
         else if(remote_status == REMOTE_DISCONNECTED)
         {
          //关掉前两个灯
          int_led_turn_off(&left_top_led);  
          int_led_turn_off(&right_top_led);
         }
         //后两个灯表示飞行状态
         //2判断当前的飞行状态
          if(flight_status == idle)
          {

            //空闲状态后两个灯慢闪  0.5s亮 0.5s灭
            if(COUNT % 5 == 0)//每5次循环执行一次，一次循环100ms，即每0.5s执行一次
            {
              int_led_toggle(&left_bottom_led);
              int_led_toggle(&right_bottom_led);
            }
          }
          else if(flight_status == normal)
          {
            //正常状态后两个灯快闪  0.2s亮 0.2s灭
            if(COUNT % 2 == 0)//每2次循环执行一次，一次循环100ms，即每0.2s执行一次
            {
              int_led_toggle(&left_bottom_led);
              int_led_toggle(&right_bottom_led);
            }
          }
          else if(flight_status == FIX_height)
          {
            //定高 后两个灯常亮
            int_led_turn_on(&left_bottom_led);
            int_led_turn_on(&right_bottom_led);
          }
          else if(flight_status == FAIL)
          {
            //故障后两个灯灭
            int_led_turn_off(&left_bottom_led);
            int_led_turn_off(&right_bottom_led);
          }

           if(COUNT == 10)//当计数器等于10时，执行以下操作
           
           {
           COUNT = 0;//计数器清零，避免溢出
           }


          //led任务 每1s执行一次
          vTaskDelayUntil(&xLastWakeTime, LED_TASK_PERIOD);
        
        }
    }

    uint8_t com_data[TX_PLOAD_WIDTH+1]={0};//定义一个接收缓冲区，用于存储接收到的数据
    void com_task (void*args)
    {
      //获取当前的基准时间
      TickType_t xLastWakeTime = xTaskGetTickCount();
      //初始化电池电压采集
      int_bat_adc_init();
      while (1)
      {     //接收遥控器数据
           uint8_t ret =  App_receive_data();
           //处理遥控器链接状态
           App_process_connect_state(ret);

           //处理关机指令
           if(remote_data.shutdown == 1)
           {
             //关闭电源

             //使用Int_IP5305T_shutdown(); 关机   功能可以实现  但是项目结构比较奇怪

             //使用freertos直接任务通知   通知电源任务   执行关机
             xTaskNotifyGive(power_task_handle);
           }
           
           //处理飞机的飞行状态
           App_process_flight_status();
           //准备回传电池电压值
           float voltage = int_bat_adc_read();
           sprintf(voltage_back_buff, "%.2f", voltage);
           // debug_printf("Voltage:%.2f\n", voltage);
        //通讯任务 每6ms执行一次
        vTaskDelay(COM_TASK_PERIOD);
        
      }
    }
