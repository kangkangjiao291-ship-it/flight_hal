#ifndef __APP_FLIGHT__
#define __APP_FLIGHT__

#include"mpu6050.h"
#include"com_debug.h"
#include"com_filter.h"
#include"com.imu.h"
#include"com_pid.h"
#include"int_motor.h"
#include"int_VL53L1X.h"
/**
 * @brief 飞行控制初始化函数  MUP6050初始化    电机初始化
 * 
 * */
void App_flight_init(void);

/**
 * @brief 根据mpu6050数据计算获取欧拉角
 * 
 * */
void App_flight_get_euler_angle(void);

/**
 * @brief 根据欧拉角计算出pid的值
 * 
 * */
void App_flight_pid_process(void);
//根据pid值计算电机的速度
void App_flight_motor_process(void);
//定高pid值计算
void App_flight_fix_height_PID(void);
#endif
