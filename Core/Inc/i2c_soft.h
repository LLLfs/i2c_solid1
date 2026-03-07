#ifndef __I2C_SOFT_H
#define __I2C_SOFT_H

#include "stm32f1xx_hal.h"  // 根据你的MCU型号调整，如stm32f4xx_hal.h/stm32g4xx_hal.h
#include <stdint.h>

/************************* 引脚宏定义（需根据硬件修改） *************************/
#define i2c_scl_port  GPIOA    // SCL引脚端口
#define i2c_sda_port  GPIOA    // SDA引脚端口
#define i2c_scl_pin   GPIO_PIN_7  // SCL引脚号
#define i2c_sda_pin   GPIO_PIN_6  // SDA引脚号
#define I2C_DELAY_US  2        // I2C时序延时（单位：us，通信不稳定可增大）

/************************* 函数声明（与源文件一一对应） *************************/
// 底层GPIO操作函数
void scl_high(void);
void sda_high(void);
void scl_low(void);
void sda_low(void);

// 读取SDA引脚电平
uint8_t sda_read(void);

// 微秒级延时函数
void I2C_DelayUs(uint32_t us);

// I2C初始化（设置SDA/SCL初始电平）
void i2c_init(void);

// I2C起始信号
void i2c_start(void);

// I2C停止信号
void i2c_stop(void);

// 等待从机应答，返回：0=收到应答，1=未收到应答/超时
uint8_t i2c_waitack(void);

// 发送应答信号（0=发送应答，1=发送非应答）
void i2c_sendack(uint8_t ack);

// 发送1个字节数据
void i2c_sendbyte(uint8_t data);

// 接收1个字节数据（ack=0：发送应答，ack=1：发送非应答），返回接收的字节
uint8_t i2c_receivebyte(uint8_t ack);

// 向I2C设备写入多个字节
// dev_addr：设备7位I2C地址（无需左移）
// reg_addr：寄存器地址
// pdata：待写入数据缓冲区
// len：写入数据长度
// 返回：0=成功，1=失败
uint8_t i2c_writebytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t* pdata, uint16_t len);

// 从I2C设备读取多个字节
// dev_addr：设备7位I2C地址（无需左移）
// reg_addr：寄存器地址
// pdata：接收数据缓冲区
// len：读取数据长度
// 返回：0=成功，1=失败
uint8_t i2c_readbytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t *pdata, uint16_t len);

#endif /* __I2C_SOFT_H */
