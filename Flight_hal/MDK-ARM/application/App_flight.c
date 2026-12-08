#include"App_flight.h"
Gyro_struct last_gyro = {0};
gyro_accel_struct gyro_accel_data = {0};
euler_struct euler_data = {0};
//遥控器数据
extern Remote_data remote_data;
//飞行状态
extern FLIGHT_STATUS flight_status;
//按下定高的飞行高度
extern uint16_t fix_height;
extern TaskHandle_t com_task_handle;
//俯仰角  PID结构体
PID_struct pit_pid = {.kp = -7.0, .ki = 0.0, .kd = 0.0};
//Y轴角速度  PID结构体  对应俯仰角的内环pid
PID_struct gyro_y_pid = {.kp = 3.0, .ki = 0.0, .kd = 0.5};
//横滚角  PID结构体
PID_struct rol_pid = {.kp = -7.0, .ki = 0.0, .kd = 0.0};
//X轴角速度  PID结构体  对应横滚角的内环pid
PID_struct gyro_x_pid = {.kp = 3.0, .ki = 0.0, .kd = 0.5};
//偏航角  PID结构体
PID_struct yaw_pid = {.kp = -3.0, .ki = 0.0, .kd = 0.0};
//Z轴角速度  PID结构体  对应偏航角的内环pid
PID_struct gyro_z_pid = {.kp = -5.0, .ki = 0.0, .kd = 0.0};

//定高PID结构体
PID_struct fix_height_pid = {.kp = -0.6, .ki = 0.0, .kd = -0.2};
//定义电机结构体
motor_struct left_top_motor = {.tim = &htim3, .channel = TIM_CHANNEL_1, .speed = 0}; //定义电机结构体，使用定时器3的通道1，初始速度为0
motor_struct left_bottom_motor = {.tim = &htim4, .channel = TIM_CHANNEL_4, .speed = 0}; //定义电机结构体，使用定时器4的通道4，初始速度为0
motor_struct right_top_motor = {.tim = &htim2, .channel = TIM_CHANNEL_2, .speed = 0}; //定义电机结构体，使用定时器2的通道1，初始速度为0
motor_struct right_bottom_motor = {.tim = &htim1, .channel = TIM_CHANNEL_3, .speed = 0}; //定义电机结构体，使用定时器1的通道3，初始速度为0


/**
 * @brief 飞行控制初始化函数  MUP6050初始化    电机初始化
 * 
 * */
void App_flight_init(void)
{
//1.初始化mpu6050
    int_MPU6050_Init();
//2.初始化电机
    int_motor_start(&left_top_motor);
    int_motor_start(&left_bottom_motor);
    int_motor_start(&right_top_motor);
    int_motor_start(&right_bottom_motor);
    //3.初始化激光测距仪
    VL53L1X_Init();
}
/**
 * @brief 根据mpu6050数据计算获取欧拉角
 * 
 * */
void App_flight_get_euler_angle(void)
{
    //1.获取mpu6050数据
    int_MPU6050_get_data(&gyro_accel_data);
   
    //2.对角速度进行低通滤波处理     对准确性要求不高   但计算一定要快
    //output =加权系数*last output + (1-加权系数)*本次测量值
   gyro_accel_data.gyro.x = Common_Filter_LowPass(gyro_accel_data.gyro.x, last_gyro.x);
   gyro_accel_data.gyro.y = Common_Filter_LowPass(gyro_accel_data.gyro.y, last_gyro.y);
   gyro_accel_data.gyro.z = Common_Filter_LowPass(gyro_accel_data.gyro.z, last_gyro.z);

   last_gyro.x = gyro_accel_data.gyro.x;
   last_gyro.y = gyro_accel_data.gyro.y;
   last_gyro.z = gyro_accel_data.gyro.z;
      //debug_printf(":%d,%d,%d\n", gyro_accel_data.gyro.x, gyro_accel_data.gyro.y, gyro_accel_data.gyro.z);
   //3.对波动变化较大的加速度  使用更高级的卡尔曼滤波器进行处理   以提高精度
   gyro_accel_data.accel.x = Common_Filter_KalmanFilter(&kfs[0], gyro_accel_data.accel.x);
   gyro_accel_data.accel.y = Common_Filter_KalmanFilter(&kfs[1], gyro_accel_data.accel.y);
   gyro_accel_data.accel.z = Common_Filter_KalmanFilter(&kfs[2], gyro_accel_data.accel.z);
      
     // debug_printf(":%d,%d,%d\n", gyro_accel_data.accel.x, gyro_accel_data.accel.y, gyro_accel_data.accel.z);
    //4.通过加速度和角速度来计算当前飞机倾斜的角度   姿态计算
    //四元数姿态解算
    Common_IMU_GetEulerAngle(&gyro_accel_data, &euler_data, 0.006);
    //俯仰角 横滚角 偏航角
    //debug_printf(":%.2f,%.2f,%.2f\n", euler_data.pit, euler_data.rol, euler_data.yaw);
}

void App_flight_pid_process(void)
{
    //俯仰角
    //1.设置目标值和测量值
    //数值转换  遥控器传来的值为0-1000，500为中值   控制范围设定为±10度
    pit_pid.desire = (remote_data.pit - 500) /50;
    //外环测量值
    pit_pid.measure = euler_data.pit;
    //内环测量值
    gyro_y_pid.measure = (gyro_accel_data.gyro.y*2000/32768.0);
    //2.计算pid值
    Common_PID_Calculate_chain(&pit_pid, &gyro_y_pid);

   // debug_printf(":%.2f,%.2f\n", gyro_y_pid.error, gyro_y_pid.output);
    
   //横滚角
   //1.设置目标值和测量值
   //数值转换  遥控器传来的值为0-1000，500为中值   控制范围设定为±10度
   rol_pid.desire = (remote_data.rol - 500) /50;
   //外环测量值
   rol_pid.measure = euler_data.rol;
   //内环测量值
   gyro_x_pid.measure = (gyro_accel_data.gyro.x*2000/32768.0);
   //2.计算pid值
   Common_PID_Calculate_chain(&rol_pid, &gyro_x_pid);

   //偏航角
    //1.设置目标值和测量值
    //数值转换  遥控器传来的值为0-1000，500为中值   控制范围设定为±10度
    yaw_pid.desire = (remote_data.yaw - 500) /50;
    //外环测量值
    yaw_pid.measure = euler_data.yaw;
    //内环测量值
    gyro_z_pid.measure = (gyro_accel_data.gyro.z*2000/32768.0);
    //2.计算pid值
    Common_PID_Calculate_chain(&yaw_pid, &gyro_z_pid);
}
/**
 * @brief 根据pid值计算出电机的速度
 * 
 * */
void App_flight_motor_process(void)
{
    //1.首先判断当前的飞行状态
   switch (flight_status)
   {
   case idle:
    //1.1 加锁状态  电机速度为0
    left_top_motor.speed = 0;
    left_bottom_motor.speed = 0;
    right_top_motor.speed = 0;
    right_bottom_motor.speed = 0;

    break;
   case normal:
    //1.2 解锁状态  
    left_top_motor.speed = remote_data.thr + gyro_y_pid.output - gyro_x_pid.output +  com_limit(gyro_z_pid.output, 100, -100);
    left_bottom_motor.speed = remote_data.thr  - gyro_y_pid.output  - gyro_x_pid.output -  com_limit(gyro_z_pid.output, 100, -100);
    right_top_motor.speed = remote_data.thr + gyro_y_pid.output + gyro_x_pid.output -  com_limit(gyro_z_pid.output, 100, -100);
    right_bottom_motor.speed = remote_data.thr - gyro_y_pid.output + gyro_x_pid.output +  com_limit(gyro_z_pid.output, 100, -100);
    case FIX_height:
   //只有定高状态才需要计算定高pid值
    left_top_motor.speed = remote_data.thr + gyro_y_pid.output - gyro_x_pid.output +  com_limit(gyro_z_pid.output, 100, -100)+fix_height_pid.output;
    left_bottom_motor.speed = remote_data.thr  - gyro_y_pid.output  - gyro_x_pid.output -  com_limit(gyro_z_pid.output, 100, -100)+fix_height_pid.output;
    right_top_motor.speed = remote_data.thr + gyro_y_pid.output + gyro_x_pid.output -  com_limit(gyro_z_pid.output, 100, -100)+fix_height_pid.output;
    right_bottom_motor.speed = remote_data.thr - gyro_y_pid.output + gyro_x_pid.output +  com_limit(gyro_z_pid.output, 100, -100)+fix_height_pid.output;
    break;
      case FAIL:
      //进行故障处理  每6ms  降低速度2点
      left_top_motor.speed -= 2;
      left_bottom_motor.speed -= 2;
      right_top_motor.speed -= 2;
      right_bottom_motor.speed -= 2;
      if(left_top_motor.speed <=0 &&  left_bottom_motor.speed <=0 && right_top_motor.speed <=0 && right_bottom_motor.speed <=0)
      {
       
        //通知故障处理完成
        xTaskNotifyGive(com_task_handle);
      }
      break;
   default:
    break;
   }
   //限制电机的速度在0-1000之间
   left_top_motor.speed = com_limit(left_top_motor.speed, 700, 0);
   left_bottom_motor.speed = com_limit(left_bottom_motor.speed, 700, 0 );
   right_top_motor.speed = com_limit(right_top_motor.speed, 700, 0 );  
   right_bottom_motor.speed = com_limit(right_bottom_motor.speed, 700, 0 );   
   //安全限制  油门设置<50时  将速度强制为0
   if(remote_data.thr < 50)
   {
    left_top_motor.speed = 0;
    left_bottom_motor.speed = 0;
    right_top_motor.speed = 0;
    right_bottom_motor.speed = 0;  
   }

    //2.设置电机的速度
    int_motor_set_speed(&left_top_motor);
    int_motor_set_speed(&left_bottom_motor);
    int_motor_set_speed(&right_top_motor);
    int_motor_set_speed(&right_bottom_motor);
}
//定高pid值计算
void App_flight_fix_height_PID(void)
{
    //1.设置目标值(按下定高按钮时  目标值为当前高度)和测量值（激光测距仪的得到高度）
    fix_height_pid.desire = fix_height;
    fix_height_pid.measure = int_VL53L1X_GetDistance();
    //2.计算pid值
    Common_PID_Calculate(&fix_height_pid);
}
