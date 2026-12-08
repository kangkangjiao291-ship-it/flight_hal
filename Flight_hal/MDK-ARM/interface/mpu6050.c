#include "mpu6050.h"

//保存偏移量的值
int32_t acc_x_offset = 0;
int32_t acc_y_offset = 0;
int32_t acc_z_offset = 0;
int32_t gyro_x_offset = 0;
int32_t gyro_y_offset = 0;
int32_t gyro_z_offset = 0;
//MPU6050写寄存器
void int_MPU6050_Write_reg(uint8_t reg, uint8_t data)
{
    //hal库有固定的I2C读写函数
    //参数：
    //1. I2C句柄
    //2. 从设备地址
    //3. 寄存器地址
    //4. 寄存器地址的位数
    //5. 写入数据的地址
    //6. 写入的字节数
    //7. 超时时间
     HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR_Write, reg, I2C_MEMADD_SIZE_8BIT, &data, 1,1000);
}

//MPU6050读寄存器
void int_MPU6050_Read_reg(uint8_t reg, uint8_t *data)
{
     //hal库有固定的I2C读写函数
    //参数：
    //1. I2C句柄
    //2. 从设备地址
    //3. 寄存器地址
    //4. 寄存器地址的位数
    //5. 存放读取数据的地址
    //6. 读取的字节数   
    //7. 超时时间
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR_Read, reg, I2C_MEMADD_SIZE_8BIT, data, 1,1000);
}

//MPU6050校准  0偏校准  在初始化完成后  进行校准
void int_MPU6050_Calibrate_offset(void)
{
   //1.等待飞机静止  保持在水平面上
   //判断是否静止标准   ：前后两次加速度的值差值小于200  连续判断100次
   Accel_struct current_accel = {0};
   Accel_struct last_accel = {0};
   uint8_t count = 0;
   int_MPU6050_get_accel(&last_accel);
   while(count < 100)
   {
       int_MPU6050_get_accel(&current_accel);
       if(abs(current_accel.x - last_accel.x) < 400 && abs(current_accel.y - last_accel.y) < 400 && abs(current_accel.z - last_accel.z) < 400)
       {
           count++;
       }
       else
       {
           count = 0;
       }
       last_accel = current_accel;
       vTaskDelay(6);
   }
   //2.飞机静止  开始校准
   gyro_accel_struct gyro_accel_data = {0};
 int32_t acc_x_sum = 0;
   int32_t acc_y_sum = 0;
   int32_t acc_z_sum = 0;
   int32_t gyro_x_sum = 0;
   int32_t gyro_y_sum = 0;
   int32_t gyro_z_sum = 0;
   for(uint8_t i = 0; i < 100; i++)
   {
       int_MPU6050_get_data(&gyro_accel_data);
       acc_x_sum += (gyro_accel_data.accel.x - 0);
       acc_y_sum += (gyro_accel_data.accel.y - 0);
       acc_z_sum += (gyro_accel_data.accel.z - 16384);
       gyro_x_sum += (gyro_accel_data.gyro.x - 0);
       gyro_y_sum += (gyro_accel_data.gyro.y - 0);
       gyro_z_sum += (gyro_accel_data.gyro.z - 0);
       vTaskDelay(6);
   }
   //3.计算校准值
   acc_x_offset = acc_x_sum / 100;
   acc_y_offset = acc_y_sum / 100;
   acc_z_offset = acc_z_sum / 100;
   gyro_x_offset = gyro_x_sum / 100;
   gyro_y_offset = gyro_y_sum / 100;
   gyro_z_offset = gyro_z_sum / 100;

}

//MPU6050初始化
void  int_MPU6050_Init(void)
{
    //1.初始化I2C  hal已经自动初始化，所以跳过这一步
    //2.初始化MPU6050  重启芯片  重置所有寄存器的值
    int_MPU6050_Write_reg(0x6b, 0x80);
    //重置完成之后  0x6b寄存器的值应为0x40  表示当前是低功耗模式
    uint8_t data = 0;
    while(data != 0x40)
    {
        int_MPU6050_Read_reg(0x6b, &data);
    }
    //唤醒MPU6050  0x6b寄存器的值为0x00  表示正常模式
    int_MPU6050_Write_reg(0x6b, 0x00);

    //3.选择合适的量程   够用的范围内越小越好  精度高
    //3.1 选择加速度量程为±2g
    int_MPU6050_Write_reg(0x1c, 0x00);
    //3.2   角速度的量程为±2000°/s
    int_MPU6050_Write_reg(0x1b, 3<<3);

    //4.关闭中断使能  用不到
    int_MPU6050_Write_reg(0x38, 0x00);

    //5.用户配置寄存器  不使用FIFO队列   不使用扩展的I2C
    int_MPU6050_Write_reg(0x6a, 0x00);
    
    //6.设置采样率  500Hz  采样率必须要大于后续的数据数据的使用频率  否则失真   香农定理  采样率必须  >= 使用频率 * 2 
    int_MPU6050_Write_reg(0x19, 0x01);
    
    //7.设置低通滤波的值为 184hz  188hz
    int_MPU6050_Write_reg(0x1a, 0x01);

    //8.配置使用的系统时钟为添加pll时钟
    int_MPU6050_Write_reg(0x6b, 0x01);

    //9.使能MPU6050 加速度传感器和角速度传感器  正常模式
    int_MPU6050_Write_reg(0x6c, 0x00);

    //10.进行测量值的校准  0偏校准
    int_MPU6050_Calibrate_offset();
}
//读取三轴角速度数据  需要进行0偏校准  本身抖动不严重
void int_MPU6050_get_gyro(Gyro_struct *gyro)
{
    uint8_t hight;
    uint8_t low;
    int_MPU6050_Read_reg(MPU_GYRO_XOUTH_REG, &hight);
    int_MPU6050_Read_reg(MPU_GYRO_XOUTL_REG, &low);
    gyro->x = (hight<<8 | low)-gyro_x_offset;
    int_MPU6050_Read_reg(MPU_GYRO_YOUTH_REG, &hight);
    int_MPU6050_Read_reg(MPU_GYRO_YOUTL_REG, &low);
    gyro->y = (hight<<8 | low)-gyro_y_offset;
    int_MPU6050_Read_reg(MPU_GYRO_ZOUTH_REG, &hight);
    int_MPU6050_Read_reg(MPU_GYRO_ZOUTL_REG, &low);
    gyro->z = (hight<<8 | low)-gyro_z_offset;
}
//读取三轴加速度数据   抖动比较严重   需要进行0偏校准  z轴值不为0
void int_MPU6050_get_accel(Accel_struct *accel)
{
     uint8_t hight;
    uint8_t low;
      int_MPU6050_Read_reg(MPU_ACCEL_XOUTH_REG, &hight);
      int_MPU6050_Read_reg(MPU_ACCEL_XOUTL_REG, &low);
      accel->x = (hight<<8 | low)-acc_x_offset;
      int_MPU6050_Read_reg(MPU_ACCEL_YOUTH_REG, &hight);
      int_MPU6050_Read_reg(MPU_ACCEL_YOUTL_REG, &low);
      accel->y = (hight<<8 | low)-acc_y_offset;
      int_MPU6050_Read_reg(MPU_ACCEL_ZOUTH_REG, &hight);
      int_MPU6050_Read_reg(MPU_ACCEL_ZOUTL_REG, &low);
      accel->z = (hight<<8 | low)-acc_z_offset;
}
//获取所有的6轴数据
void int_MPU6050_get_data(gyro_accel_struct *data)
{
    int_MPU6050_get_gyro(&data->gyro);
    int_MPU6050_get_accel(&data->accel);
}
