#include "i2c_soft.h"

// 修复：正确的微秒级延时函数（基于SysTick）
void I2C_DelayUs(uint32_t us)
{
    uint32_t target = SysTick->VAL - (HAL_RCC_GetHCLKFreq() / 1000000) * us;
    if(target < 0) target += SysTick->LOAD;
    while(SysTick->VAL > target);
}

// 底层GPIO操作
void scl_high(){ HAL_GPIO_WritePin(i2c_scl_port, i2c_scl_pin, GPIO_PIN_SET); }
void sda_high(){ HAL_GPIO_WritePin(i2c_sda_port, i2c_sda_pin, GPIO_PIN_SET); }
void scl_low(){ HAL_GPIO_WritePin(i2c_scl_port, i2c_scl_pin, GPIO_PIN_RESET); }
void sda_low(){ HAL_GPIO_WritePin(i2c_sda_port, i2c_sda_pin, GPIO_PIN_RESET); }
uint8_t sda_read(){ return HAL_GPIO_ReadPin(i2c_sda_port, i2c_sda_pin); }

void i2c_init()
{
    sda_high();
    scl_high();
}

// I2C起始信号（时序优化）
void i2c_start()
{
    sda_high();
    scl_high();
    I2C_DelayUs(I2C_DELAY_US);
    sda_low();  // SDA在SCL高时拉低 = 起始信号
    I2C_DelayUs(I2C_DELAY_US);
    scl_low();
}

// I2C停止信号
void i2c_stop()
{
    sda_low();
    scl_low();
    I2C_DelayUs(I2C_DELAY_US);
    scl_high();
    I2C_DelayUs(I2C_DELAY_US);
    sda_high();  // SDA在SCL高时拉高 = 停止信号
    I2C_DelayUs(I2C_DELAY_US);
}

// 等待从机应答（增加超时保护）
uint8_t i2c_waitack()
{
    uint8_t retry = 0;
    sda_high();  // 释放SDA，等待从机拉低
    I2C_DelayUs(I2C_DELAY_US);
    scl_high();
    I2C_DelayUs(I2C_DELAY_US);

    while(sda_read() == 1)
    {
        retry++;
        if(retry > 100)  // 缩短超时，避免卡死
        {
            i2c_stop();
            return 1;  // 无应答
        }
    }
    scl_low();
    return 0;  // 有应答
}

// 发送应答/非应答
void i2c_sendack(uint8_t ack)
{
    scl_low();
    ack ? sda_high() : sda_low();  // 1=非应答，0=应答
    I2C_DelayUs(I2C_DELAY_US);
    scl_high();
    I2C_DelayUs(I2C_DELAY_US);
    scl_low();
    sda_high();  // 释放SDA
}

// 发送1字节数据
void i2c_sendbyte(uint8_t data)
{
    scl_low();
    for(uint8_t i=0; i<8; i++)
    {
        (data & 0x80) ? sda_high() : sda_low();
        data <<= 1;
        I2C_DelayUs(I2C_DELAY_US);
        scl_high();
        I2C_DelayUs(I2C_DELAY_US);
        scl_low();
        I2C_DelayUs(I2C_DELAY_US);
    }
}

// 接收1字节数据
uint8_t i2c_receivebyte(uint8_t ack)
{
    uint8_t data = 0;
    sda_high();  // 释放SDA
    for(uint8_t i=0; i<8; i++)
    {
        scl_low();
        I2C_DelayUs(I2C_DELAY_US);
        scl_high();
        I2C_DelayUs(I2C_DELAY_US);
        data <<= 1;
        if(sda_read()) data |= 0x01;
    }
    scl_low();
    i2c_sendack(ack);
    return data;
}

// 写多个字节
uint8_t i2c_writebytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t* pdata, uint16_t len)
{
    i2c_start();
    // 发送设备写地址（7位地址左移1位 + 写位0）
    i2c_sendbyte( (dev_addr << 1) & 0xFE );
    if(i2c_waitack() != 0) { i2c_stop(); return 1; }

    // 发送寄存器地址
    i2c_sendbyte(reg_addr);
    if(i2c_waitack() != 0) { i2c_stop(); return 1; }

    // 发送数据
    for(uint16_t i=0; i<len; i++)
    {
        i2c_sendbyte(pdata[i]);
        if(i2c_waitack() != 0) { i2c_stop(); return 1; }
    }

    i2c_stop();
    return 0;
}

// 读多个字节
uint8_t i2c_readbytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t *pdata, uint16_t len)
{
    i2c_start();
    // 发送设备写地址（先写寄存器地址）
    i2c_sendbyte( (dev_addr << 1) & 0xFE );
    if(i2c_waitack() != 0) { i2c_stop(); return 1; }

    // 发送寄存器地址
    i2c_sendbyte(reg_addr);
    if(i2c_waitack() != 0) { i2c_stop(); return 1; }

    // 重复起始信号，切换为读模式
    i2c_start();
    i2c_sendbyte( (dev_addr << 1) | 0x01 );  // 读位1
    if(i2c_waitack() != 0) { i2c_stop(); return 1; }

    // 接收数据
    for(uint16_t i=0; i<len; i++)
    {
        pdata[i] = i2c_receivebyte( (i == len-1) ? 1 : 0 );  // 最后1字节发非应答
    }

    i2c_stop();
    return 0;
}
