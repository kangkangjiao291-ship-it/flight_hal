#ifndef __COM_CONFIG_H__
#define __COM_CONFIG_H__

#include "main.h"
//定义遥控器链接状态枚举
typedef enum
{
REMOTE_CONNECTED = 0, //遥控器连接
REMOTE_DISCONNECTED = 1 //遥控器断开连接

}REMOTE_STATUS;
//飞行状态枚举
typedef enum
{   
idle = 0, //空闲状态
normal = 1, //正常状态
FIX_height = 2, //固定高度状态
FAIL = 3 //故障状态
}FLIGHT_STATUS;

//油门解锁状态
typedef enum
{
FREE = 0, 
max = 1, //锁定状态
leave_max = 2, //离开最大状态
min=3, //最小状态
unlock = 4 //解锁状态，
}THR_STATUS;


typedef struct
{
    uint16_t thr;
    uint16_t yaw;
    uint16_t pit;
    uint16_t rol;
    uint8_t shutdown;//1:关闭 0:开启
    uint8_t fix_height;//1:切换固定高度和不固定高度   0：不切换


} Remote_data;

//定义帧头校验的值
#define FRAME_HEAD_CHECK_1 'J'
#define FRAME_HEAD_CHECK_2 'h'
#define FRAME_HEAD_CHECK_3 'K'

//陀螺仪数据
typedef struct
{
    int16_t x;   //往右飞为正   横滚角
    int16_t y;  //向前飞转动为正   俯仰角
    int16_t z;   // 往左转动为正   偏航角
} Gyro_struct;

typedef struct
{
    int16_t x;   // 往前为正
    int16_t y;   //往左飞为正   
    int16_t z;  //朝上的加速度为正
} Accel_struct;

typedef struct
{
    Gyro_struct gyro;
    Accel_struct accel;
} gyro_accel_struct;
 
//解算得到的欧拉角
typedef struct
{
    float yaw;
    float pit;
    float rol;
} euler_struct;
 
#endif
