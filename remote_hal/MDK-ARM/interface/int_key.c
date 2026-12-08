#include"int_key.h"



KEY_type Int_Key_Get(void)
{
 if(HAL_GPIO_ReadPin(KEY_UP_GPIO_Port,KEY_UP_Pin) == GPIO_PIN_RESET)
 {
    // 电弧抖动  需要进行消抖处理
    vTaskDelay(5);
    if(HAL_GPIO_ReadPin(KEY_UP_GPIO_Port,KEY_UP_Pin) == GPIO_PIN_RESET)
    {
        //人通常按下的按键时间比较长  为了不多次判断  等待抬起按键才返回
        while(HAL_GPIO_ReadPin(KEY_UP_GPIO_Port,KEY_UP_Pin) == GPIO_PIN_RESET)
        {
         vTaskDelay(1);
        }
        return KEY_UP;
    }
 }
 else if(HAL_GPIO_ReadPin(KEY_DOWN_GPIO_Port,KEY_DOWN_Pin) == GPIO_PIN_RESET)
 {
    // 电弧抖动  需要进行消抖处理
    vTaskDelay(5);
    if(HAL_GPIO_ReadPin(KEY_DOWN_GPIO_Port,KEY_DOWN_Pin) == GPIO_PIN_RESET)
    {
        //人通常按下的按键时间比较长  为了不多次判断  等待抬起按键才返回
        while(HAL_GPIO_ReadPin(KEY_DOWN_GPIO_Port,KEY_DOWN_Pin) == GPIO_PIN_RESET)
        {
         vTaskDelay(1);
        }
        return KEY_DOWN;
    }
   }
 else if(HAL_GPIO_ReadPin(KEY_LEFT_GPIO_Port,KEY_LEFT_Pin) == GPIO_PIN_RESET)
 {
    // 电弧抖动  需要进行消抖处理
    vTaskDelay(5);
    if(HAL_GPIO_ReadPin(KEY_LEFT_GPIO_Port,KEY_LEFT_Pin) == GPIO_PIN_RESET)
    {
        //人通常按下的按键时间比较长  为了不多次判断  等待抬起按键才返回
        while(HAL_GPIO_ReadPin(KEY_LEFT_GPIO_Port,KEY_LEFT_Pin) == GPIO_PIN_RESET)
        {
         vTaskDelay(1);
        }
        return KEY_LEFT;
    }
 }
 else if(HAL_GPIO_ReadPin(KEY_RIGHT_GPIO_Port,KEY_RIGHT_Pin) == GPIO_PIN_RESET)
 {
    // 电弧抖动  需要进行消抖处理
    vTaskDelay(5);
    if(HAL_GPIO_ReadPin(KEY_RIGHT_GPIO_Port,KEY_RIGHT_Pin) == GPIO_PIN_RESET)
    {
        //人通常按下的按键时间比较长  为了不多次判断  等待抬起按键才返回
        while(HAL_GPIO_ReadPin(KEY_RIGHT_GPIO_Port,KEY_RIGHT_Pin) == GPIO_PIN_RESET)
        {
         vTaskDelay(1);
        }
        return KEY_RIGHT;
    }
    }
    else if (HAL_GPIO_ReadPin(KEY_LEFT_X_GPIO_Port,KEY_LEFT_X_Pin) == GPIO_PIN_RESET)
    {
      // 电弧抖动  需要进行消抖处理
    vTaskDelay(5);
    if(HAL_GPIO_ReadPin(KEY_LEFT_X_GPIO_Port,KEY_LEFT_X_Pin) == GPIO_PIN_RESET)
    {
        //人通常按下的按键时间比较长  为了不多次判断  等待抬起按键才返回
        while(HAL_GPIO_ReadPin(KEY_LEFT_X_GPIO_Port,KEY_LEFT_X_Pin) == GPIO_PIN_RESET)
        {
         vTaskDelay(1);
        }
        return KEY_LEFT_X;
    }
    }
    else if (HAL_GPIO_ReadPin(KEY_RIGHT_X_GPIO_Port,KEY_RIGHT_X_Pin) == GPIO_PIN_RESET)
    {
      //从此开始计时 长按为超过1s
      TickType_t COUNT1 = xTaskGetTickCount();
      //电弧消抖  
      vTaskDelay(5);
      if(HAL_GPIO_ReadPin(KEY_RIGHT_X_GPIO_Port,KEY_RIGHT_X_Pin) == GPIO_PIN_RESET)
      {
        //人通常按下的按键时间比较长  为了不多次判断  等待抬起按键才返回
        while(HAL_GPIO_ReadPin(KEY_RIGHT_X_GPIO_Port,KEY_RIGHT_X_Pin) == GPIO_PIN_RESET)
        {
         vTaskDelay(1);
        }

        TickType_t COUNT2 = xTaskGetTickCount();
        if(COUNT2 - COUNT1 > 1000)
        {
          return KEY_RIGHT_X_LONG;
        }
        else
        {
          return KEY_RIGHT_X;
        }
      }
     
    }
    
 else
 {
    return KEY_NONE;
 }

 }