#include "App_process_data.h"

//摇杆数据结构体
JOYSTICK_struct Joystick={0};
Remote_data remote_data={0};

//区分一下摇杆的控制值和按键的微调值
int16_t key_pit_offset=0;//往前飞是正
int16_t key_roll_offset=0;//往右飞是正


//摇杆零偏量
int16_t thr_offset=0;
int16_t yaw_offset=0;
int16_t pit_offset=0;
int16_t rol_offset=0;



//校准摇杆函数
void App_calibrate_Joystick(void)
{
    //零偏校准的逻辑就是减去零偏的值
    //首先清空按键的微调值
    key_pit_offset=0;
    key_roll_offset=0;
    //多次读取求平均值
    int16_t thr_sum=0;
    int16_t yaw_sum=0;
    int16_t pit_sum=0;
    int16_t rol_sum=0;
    for(int i=0;i<10;i++)
    {
        App_Process_Joystick_data();
        thr_sum+=Joystick.thr-0;
        yaw_sum+=Joystick.yaw-500;
        pit_sum+=Joystick.pit-500;
        rol_sum+=Joystick.rol-500;
        vTaskDelay(10);
    }
    thr_offset+=thr_sum/10;
    yaw_offset+=yaw_sum/10;
    pit_offset+=pit_sum/10;
    rol_offset+=rol_sum/10;
  
}



//处理按键任务
void App_Process_Key_data(void)
{
     KEY_type key=Int_Key_Get();
        if(key==KEY_UP)
        {
           //向前飞微调   俯仰角＋
           key_pit_offset+=10;
        }
       else if(key==KEY_DOWN)
        {
           //向后飞微调   俯仰角－
           key_pit_offset-=10;
        }
        else if(key==KEY_LEFT)
        {
           //向左飞微调   偏航角－
           key_roll_offset-=10;
        }
        else if(key==KEY_RIGHT)
        {
           //向右飞微调   偏航角＋
           key_roll_offset+=10;
        }
        else if(key==KEY_LEFT_X)
        {
           //关闭无人机
           remote_data.shutdown=1;
        }
        else if(key==KEY_RIGHT_X)
        {
           //固定高度
           remote_data.fix_height=1;
        }
        else if(key==KEY_RIGHT_X_LONG)
        {
           //校准摇杆
           App_calibrate_Joystick();
        }

    }

//处理摇杆任务       修正极性相位和标准值
void App_Process_Joystick_data(void)
{
      //如何解决freertos的相同优先级的任务切换问题
      //使用临界区解决
      taskENTER_CRITICAL();


    //1.获取摇杆值
      Int_Joystick_Get(&Joystick);
      //2.处理摇杆的范围和极性   想要摇杆的值在0-1000之间   实际ADC的范围是0——4095
      Joystick.thr=1000-(Joystick.thr*1000/4095);
      Joystick.yaw=1000-(Joystick.yaw*1000/4095);   
      Joystick.pit=1000-(Joystick.pit*1000/4095);
      Joystick.rol=1000-(Joystick.rol*1000/4095);
      //3.校准摇杆零偏量
      Joystick.thr-=thr_offset;
      Joystick.yaw-=yaw_offset;
      Joystick.pit-=pit_offset;
      Joystick.rol-=rol_offset;
      //4.考虑按键的微调值
      Joystick.pit+=key_pit_offset;
      Joystick.rol+=key_roll_offset;
      //5.限幅处理
      Joystick.thr=com_limit(Joystick.thr,0,1000);
      Joystick.yaw=com_limit(Joystick.yaw,0,1000);
      Joystick.pit=com_limit(Joystick.pit,0,1000);
      Joystick.rol=com_limit(Joystick.rol,0,1000);
      //6.退出临界区
      taskEXIT_CRITICAL();
      //将处理完成的数据赋值给remote_data结构体
      remote_data.thr=Joystick.thr;
      remote_data.yaw=Joystick.yaw;
      remote_data.pit=Joystick.pit;
      remote_data.rol=Joystick.rol;

      //debug_printf  (":%d,%d,%d,%d\n",Joystick.thr,Joystick.yaw,Joystick.pit,Joystick.rol);
}