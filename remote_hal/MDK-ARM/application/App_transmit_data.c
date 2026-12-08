#include"App_transmit_data.h"

extern  Remote_data remote_data;    //遥控器数据结构体
uint8_t transmit_buff[TX_PLOAD_WIDTH]={0}; //发送数据缓冲区

uint8_t post_buff[TX_PLOAD_WIDTH]={0}; //接收数据缓冲区
//将遥控器的数据打包发送到飞机SI24R1模块
void App_Transmit_data(void)
{

   //发送数据
   //考虑数据的唯一性和可靠性
   //帧头校验指定发送给对应的设备  唯一性
   ///发送数据结尾    添加检验和（将发送的数据累加得到的值添加到数据的末尾） 可靠性

   uint32_t sum = 0;
   //帧头校验设置为3字节   数据本身是10字节   校验和为4字节    总共17字节
      transmit_buff[0] = FRAME_HEAD_CHECK_1;
      transmit_buff[1] = FRAME_HEAD_CHECK_2;
      transmit_buff[2] = FRAME_HEAD_CHECK_3;
//   数据本身  高八位在前
      transmit_buff[3] = (remote_data.thr >> 8)&0xFF;
      transmit_buff[4] = remote_data.thr&0xFF;
      transmit_buff[5] = (remote_data.yaw >> 8)&0xFF;
      transmit_buff[6] = remote_data.yaw&0xFF;
      transmit_buff[7] = (remote_data.pit>> 8)&0xFF;
      transmit_buff[8] = remote_data.pit&0xFF;
      transmit_buff[9] = (remote_data.rol >> 8)&0xFF;
      transmit_buff[10] = remote_data.rol&0xFF;
      //关机和定高
      //加一个临界区
      portENTER_CRITICAL();
      //关机和定高
      transmit_buff[11] = remote_data.shutdown&0xFF;
      remote_data.shutdown = 0;
      transmit_buff[12] = remote_data.fix_height&0xFF;
      remote_data.fix_height = 0;
      portEXIT_CRITICAL();

     for(int i = 0;i<13;i++)
     {
        sum += transmit_buff[i];
     }
//   校验和  4字节  高位在前
      transmit_buff[13] = (sum >> 24)&0xFF;
      transmit_buff[14] = (sum >> 16)&0xFF;
      transmit_buff[15] = (sum >> 8)&0xFF;
      transmit_buff[16] = sum&0xFF;

      //debug_printf  (":%d,%d,%d,%d,%d,%d\n",remote_data.thr,remote_data.yaw,remote_data.pit,remote_data.rol,remote_data.shutdown,remote_data.fix_height);
        //切换到发送模式
   Int_SI24R1_TX_Mode();
      //发送数据
     uint8_t ret =  Int_SI24R1_TxPacket(transmit_buff);
   //切换回接收模式
   Int_SI24R1_RX_Mode();
     //判断是否发送成功
     if(ret == 0)
   {
   uint16_t count =500;
   while(Int_SI24R1_RxPacket(post_buff) == 1 && count--)
   {
   }
     // debug_printf  ("post_buff:%s\n",post_buff);
   }


}
