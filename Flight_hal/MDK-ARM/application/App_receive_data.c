#include "App_receive_data.h"
//遥控连接状态
extern  REMOTE_STATUS remote_status;
//遥控器数据
extern Remote_data remote_data;
//飞行状态
extern FLIGHT_STATUS flight_status;
//油门解锁状态
 THR_STATUS thr_status = FREE;
 //max状态的进入时间
 uint32_t max_enter_time = 0;
 //min状态的进入时间
 uint32_t min_enter_time = 0;


uint8_t rx_buff[TX_PLOAD_WIDTH];

//按下定高的飞行高度
 extern uint16_t fix_height ;
 
 //电池电压
 extern uint8_t voltage_back_buff[TX_PLOAD_WIDTH];

//重试次数
uint8_t retry_count = 0;

//接收遥控器的数据    解析为结构体

//返回值为0校验通过，为1校验失败
uint8_t App_receive_data(void)
{
    memset(rx_buff, 0, TX_PLOAD_WIDTH);
    
      uint8_t ret = Int_SI24R1_RxPacket(rx_buff);

      //校验是否接收成功
      if(ret == 0)
      {
        //已经收到遥控数据，准备回传  改为发送模式
        Int_SI24R1_TX_Mode();

        uint16_t count = 500;
        while ( Int_SI24R1_TxPacket(voltage_back_buff)==1 && count--)
        {
        }
       Int_SI24R1_RX_Mode();
      }
      
      //校验数据长度
      if( strlen((char*)rx_buff) == 0)
      {
        return 1;
      }
      //1.帧头校验
      if(rx_buff[0] != FRAME_HEAD_CHECK_1 || rx_buff[1] != FRAME_HEAD_CHECK_2 || rx_buff[2] != FRAME_HEAD_CHECK_3)
      {
        return 1;
      }
      //2.帧尾校验
      uint32_t sum = 0;
      uint32_t sum_receive = 0;
      for(uint8_t i = 0; i <13; i++)
      {
        sum += rx_buff[i];
      }
      //高位在前
      sum_receive = rx_buff[13]<<24 | rx_buff[14]<<16 | rx_buff[15]<<8 | rx_buff[16];
      if(sum != sum_receive)
      {
        return 1;
      }
     //保存数据
       remote_data.thr = rx_buff[3]<<8 | rx_buff[4];
       remote_data.yaw = rx_buff[5]<<8 | rx_buff[6];
       remote_data.pit = rx_buff[7]<<8 | rx_buff[8];
       remote_data.rol = rx_buff[9]<<8 | rx_buff[10];
       remote_data.shutdown = rx_buff[11];
       remote_data.fix_height = rx_buff[12];

       //debug_printf(":%d,%d,%d,%d,%d,%d\n", remote_data.thr, remote_data.yaw, remote_data.pit, remote_data.rol, remote_data.shutdown, remote_data.fix_height);
       
       return 0;
}
//处理遥控器链接状态
void App_process_connect_state(uint8_t ret)
{
    if(ret == 0)
    {
        //校验通过//数据接收成功一次即为连接成功
        //此处使用全局变量，只有当前一个地方会更改，led灯控任务只读取该变量
        remote_status = REMOTE_CONNECTED;
        retry_count = 0;
    }
    else if(ret == 1)
    {
        //校验不通过
        retry_count++;
        if(retry_count >= MAX_RETRY_COUNT)
        {
            //重试次数超过最大重试次数，认为连接失败
            remote_status = REMOTE_DISCONNECTED;
            retry_count = 0;
        }
    }
}


//处理解锁逻辑
//返回值为0解锁成功，为1解锁失败
static  uint8_t App_process_unlock (void)
{
  // 考虑安全问题   解锁完成的最终状态应该是油门为0，   
  switch (thr_status)
  {
  case FREE:
    if(remote_data.thr >= 900)
    {
      thr_status = max;
      
      max_enter_time = xTaskGetTickCount();
    }
    break;
  case max:
    if(remote_data.thr < 900)
    {
      if(xTaskGetTickCount() - max_enter_time >=1000)
      {
        thr_status = leave_max;
      }
      else
      {
        thr_status = FREE;
      }
    }
    
    break;
  case leave_max:
    if(remote_data.thr <= 100)
    {
      thr_status = min;
      min_enter_time = xTaskGetTickCount();
    }
    break;
  case min:
    if(xTaskGetTickCount() - min_enter_time <=1000)
    {
      if(remote_data.thr >= 100)
      {
        thr_status = FREE;
      }
    }
    else
    {
      thr_status = unlock;
    }
    break;
  case unlock:
    /* code */
    break;
  
  default:
    break;
  }   
  if(thr_status == unlock)
  {
    //解锁成功
    return 0;
  }
  return 1;

}
//处理飞机的飞行状态
void App_process_flight_status(void)
{
//使用状态机逻辑实现
//使用轮询调用判断当前的状态

switch (flight_status)
{
case idle:
  if (App_process_unlock() == 0)
  {
    //解锁成功
    flight_status = normal;
    //解锁成功后，需要将解锁状态重置
    thr_status = FREE;
  }
  
  break;
case normal:
//进入定高
  if (remote_data.fix_height == 1)
  {
    //切换固定高度
    flight_status = FIX_height;
    remote_data.fix_height = 0;
    //记录当前高度为目标高度
  fix_height = int_VL53L1X_GetDistance(); 
  }
//进入故障状态
  if (remote_status == REMOTE_DISCONNECTED)
  {
    //关闭
    flight_status = FAIL;
  }

   break;
case FIX_height:
//取消定高

    if (remote_data.fix_height == 1)
    {
      flight_status = normal;
      remote_data.fix_height = 0;
    }
    //进入故障状态
  if (remote_status == REMOTE_DISCONNECTED)
  {
    //关闭
    flight_status = FAIL;
  }

  
   break;
case FAIL:
  //处理失联状态   缓慢停止电机
//等待故障处理完成
 ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  flight_status = idle;

   break;
default:
  break;
}

}
