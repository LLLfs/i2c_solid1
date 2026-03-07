#include "mpu6050.h"
#include "i2c_soft.h"
#include "math.h"

int16_t Accel_X_RAW = 0;
int16_t Accel_Y_RAW = 0;
int16_t Accel_Z_RAW = 0;
int16_t Gyro_X_RAW = 0;
int16_t Gyro_Y_RAW = 0;
int16_t Gyro_Z_RAW = 0;

extern float Ax, Ay, Az, Gx, Gy, Gz;
float roll_a, pitch_a;
float roll_g, pitch_g, yaw_g;
extern float roll, pitch, yaw;

void MPU6050_Init(void)
{
    uint8_t check = 0;
    uint8_t Data = 0;

    // 第一步：读取WHO_AM_I寄存器，验证通信
    if(i2c_readbytes(MPU6050_ADDR>>1, WHO_AM_I_REG, &check, 1) != 0)
    {
        // 通信失败，可通过串口打印提示
        return;
    }

    // MPU6050的WHO_AM_I默认值是0x68
    if (check == 0x68)
    {
        // 电源管理1：唤醒设备（0x00=使用内部8MHz晶振，关闭睡眠）
        Data = 0x00;
        i2c_writebytes(MPU6050_ADDR>>1, PWR_MGMT_1_REG, &Data, 1);

        // 电源管理2：默认值即可
        Data = 0x00;
        i2c_writebytes(MPU6050_ADDR>>1, PWR_MGMT_2_REG, &Data, 1);

        // 配置寄存器：低通滤波，带宽5Hz
        Data = 0x06;
        i2c_writebytes(MPU6050_ADDR>>1, CONFIG, &Data, 1);

        // 采样率分频器：采样率=1000/(1+9)=100Hz
        Data = 0x09;
        i2c_writebytes(MPU6050_ADDR>>1, SMPLRT_DIV_REG, &Data, 1);

        // 加速度计配置：±2g（0x00），灵敏度16384 LSB/g
        Data = 0x00;
        i2c_writebytes(MPU6050_ADDR>>1, ACCEL_CONFIG_REG, &Data, 1);

        // 陀螺仪配置：±2000°/s（0x18），灵敏度16.4 LSB/(°/s)
        Data = 0x18;
        i2c_writebytes(MPU6050_ADDR>>1, GYRO_CONFIG_REG, &Data, 1);
    }
}

void MPU6050_Read_Accel(void)
{
    uint8_t Rec_Data[6] = {0};
    // 注意：MPU6050_ADDR是0xD0（8位），需右移1位得到7位地址0x68
    if(i2c_readbytes(MPU6050_ADDR>>1, ACCEL_XOUT_H_REG, Rec_Data, 6) == 0)
    {
        Accel_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
        Accel_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
        Accel_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);

        // 转换为实际物理值（g为单位）
        Ax = (float)Accel_X_RAW / 16384.0f;
        Ay = (float)Accel_Y_RAW / 16384.0f;
        Az = (float)Accel_Z_RAW / 16384.0f;
    }
    else
    {
        // 读取失败，清零避免脏数据
        Ax = Ay = Az = 0.0f;
    }
}

void MPU6050_Read_Gyro(void)
{
    uint8_t Rec_Data[6] = {0};
    if(i2c_readbytes(MPU6050_ADDR>>1, GYRO_XOUT_H_REG, Rec_Data, 6) == 0)
    {
        Gyro_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
        Gyro_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
        Gyro_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);

        // 转换为实际物理值（°/s为单位）
        Gx = (float)Gyro_X_RAW / 16.4f;
        Gy = (float)Gyro_Y_RAW / 16.4f;
        Gz = (float)Gyro_Z_RAW / 16.4f;
    }
    else
    {
        Gx = Gy = Gz = 0.0f;
    }
}
