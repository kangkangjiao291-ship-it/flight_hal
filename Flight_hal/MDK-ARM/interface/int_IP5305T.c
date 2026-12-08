  #include "int_IP5305T.h"
  
  // 电源管理任务  周期10s启动一次电源避免自动关机
   void Int_IP5305T_start(void)
   {
   
    HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_RESET); //设置PB15为低电平，启动电源
    vTaskDelay(100);
     HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_SET); //设置PB15为高电平，保持电源稳定
   }


    // 关闭电源
   void Int_IP5305T_shutdown(void)
   {
    //1s钟之内连按两次电源键，即可关闭电源
     HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_RESET); //设置PB15为低电平，启动电源
    vTaskDelay(100);
     HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_SET); //设置PB15为高电平，保持电源稳定
     vTaskDelay(200);
      HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_RESET); //设置PB15为低电平，启动电源
    vTaskDelay(100);
     HAL_GPIO_WritePin(POWER_KEY_GPIO_Port, POWER_KEY_Pin, GPIO_PIN_SET); //设置PB15为高电平，保持电源稳定
   }
