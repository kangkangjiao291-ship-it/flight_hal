#include "App_display.h"
extern  Remote_data remote_data;    //遥控器数据结构体
//回传的电压值
 extern uint8_t post_buff[TX_PLOAD_WIDTH];
void App_Display_show_bar(uint8_t x,uint8_t y,uint8_t count)
{
    if(count<13)
    {
        OLED_Show_CH(x,y,12+count,12,1);
    }
    else
    {
        count = 10;
    }
}
/**
 * @brief 初始化显示
 * 
 * 
 * 
 */
void App_Display_init(void)
{
    OLED_Init();
}

/**
 * @brief 循环执行刷写屏幕
 * 
 * 
 * 
 */
void App_Display_show(void)
{
   //将显示内容写入到缓存中
    // (1) X坐标 （2） Y轴坐标 （3） 字符串 （4） 字符大小 （5） 字体颜色（模式）  
    //OLED_ShowString(0, 0, "Hello World!", 12, 1);
     //第一行显示
     OLED_Show_CH(LINE1_BEGIN,Y0,3,16,1);
     OLED_Show_CH(LINE1_BEGIN+16,Y0,4,16,1);
     OLED_Show_CH(72,0,5,16,1);

     //第二行显示  信道
     uint8_t buf[3] = {0};
     sprintf((char*)buf,"%03d",CHANNEL);
     OLED_ShowString(LINE2_BEGIN,Y1,buf,12,1);
     
     //显示剩余的无人机电压
      OLED_ShowString(LINE2_BEGIN+64 ,Y1,"V:",12,1);
      OLED_ShowString(LINE2_BEGIN+76 ,Y1,post_buff,12,1);
     //第三行显示  thr  rol
     uint8_t count = 0;
     OLED_ShowString(LINE3_BEGIN,Y2,"THR:",12,1);
     if(remote_data.thr>500)
     {
        count = (remote_data.thr-500)/41;
        App_Display_show_bar(35,Y2,12);
         App_Display_show_bar(47,Y2,count);
     }
     else
     {
         count = (remote_data.thr)/41;
        App_Display_show_bar(35,Y2,count);
         App_Display_show_bar(47,Y2,0);
     }
      
     OLED_ShowString(65,Y2,"ROL:",12,1);
if(remote_data.rol>500)
     {
        count = (remote_data.rol-500)/41;
        App_Display_show_bar(95,Y2,12);
         App_Display_show_bar(107,Y2,count);
     }
     else
     {
         count = (remote_data.rol)/41;
        App_Display_show_bar(95,Y2,count);
         App_Display_show_bar(107,Y2,0);
     }



     //第四行显示  pit  yaw
     OLED_ShowString(LINE3_BEGIN,38,"PIT:",12,1);
     if(remote_data.pit>500)
     {
        count = (remote_data.pit-500)/41;
        App_Display_show_bar(35,38,12);
         App_Display_show_bar(47,38,count);
     }
     else
     {
         count = (remote_data.pit)/41;
        App_Display_show_bar(35,38,count);
         App_Display_show_bar(47,38,0);
     }
      
     OLED_ShowString(65,38,"YAW:",12,1);
if(remote_data.yaw>500)
     {
        count = (remote_data.yaw-500)/41;
        App_Display_show_bar(95,38,12);
         App_Display_show_bar(107,38,count);
     }
     else
     {
         count = (remote_data.yaw)/41;
        App_Display_show_bar(95,38,count);
         App_Display_show_bar(107,38,0);
     }


    //调用刷写才能真正的显示到屏幕上
    OLED_Refresh_Gram();
}
