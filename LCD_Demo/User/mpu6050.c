/**
  ******************************************************************************
  * @file    mpu6050.c
  * @brief   野火指南者 MPU6050 六轴模块 硬件 I2C1 驱动
  *
  *          SCL=PB6  SDA=PB7  AD0 接地 -> 7 位地址 0x68
  ******************************************************************************
  */

#include "mpu6050.h"

#define MPU6050_ADDR        0x68u    /* 7 位地址，AD0 接地 */

/* 寄存器地址 */
#define MPU_PWR_MGMT_1     0x6Bu
#define MPU_GYRO_CONFIG    0x1Bu
#define MPU_ACCEL_CONFIG    0x1Cu
#define MPU_SMPLRT_DIV     0x19u
#define MPU_CONFIG          0x1Au
#define MPU_ACCEL_XOUT_H   0x3Bu

/* ------------------------------ 内部延时 ---------------------------- */
static void MPU_Delay_ms(uint32_t ms)
{
    uint32_t i, j;
    for (i = 0u; i < ms; i++)
    {
        for (j = 0u; j < 7200u; j++) { ; }
    }
}

/* 等待 I2C 事件（带超时，防止死锁） */
static void MPU_WaitEvent(uint32_t event)
{
    uint32_t timeout = 100000u;
    while (I2C_CheckEvent(I2C1, event) == ERROR)
    {
        if (--timeout == 0u) { break; }
    }
}

/* 写一个寄存器 */
static void MPU_WriteReg(uint8_t reg, uint8_t data)
{
    I2C_GenerateSTART(I2C1, ENABLE);
    MPU_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT);

    I2C_Send7bitAddress(I2C1, MPU6050_ADDR << 1, I2C_Direction_Transmitter);
    MPU_WaitEvent(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);

    I2C_SendData(I2C1, reg);
    MPU_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED);

    I2C_SendData(I2C1, data);
    MPU_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED);

    I2C_GenerateSTOP(I2C1, ENABLE);
}

/* 连续读取 len 个字节 */
static void MPU_ReadBuffer(uint8_t reg, uint8_t * buf, uint8_t len)
{
    I2C_GenerateSTART(I2C1, ENABLE);
    MPU_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT);

    I2C_Send7bitAddress(I2C1, MPU6050_ADDR << 1, I2C_Direction_Transmitter);
    MPU_WaitEvent(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);

    I2C_SendData(I2C1, reg);
    MPU_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED);

    I2C_GenerateSTART(I2C1, ENABLE);
    MPU_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT);

    I2C_Send7bitAddress(I2C1, MPU6050_ADDR << 1, I2C_Direction_Receiver);
    MPU_WaitEvent(I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED);

    while (len > 0u)
    {
        if (len == 1u)
        {
            I2C_AcknowledgeConfig(I2C1, DISABLE);
        }
        MPU_WaitEvent(I2C_EVENT_MASTER_BYTE_RECEIVED);
        *buf++ = I2C_ReceiveData(I2C1);
        len--;
    }

    I2C_AcknowledgeConfig(I2C1, ENABLE);
    I2C_GenerateSTOP(I2C1, ENABLE);
}

/* ------------------------------ 对外接口 ---------------------------- */
void MPU6050_Init(void)
{
    GPIO_InitTypeDef  gi;
    I2C_InitTypeDef   i2c;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);

    /* PB6=SCL PB7=SDA 复用开漏 */
    gi.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
    gi.GPIO_Mode  = GPIO_Mode_AF_OD;
    gi.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gi);

    i2c.I2C_ClockSpeed          = 400000u;
    i2c.I2C_Mode                = I2C_Mode_I2C;
    i2c.I2C_DutyCycle           = I2C_DutyCycle_2;
    i2c.I2C_OwnAddress1         = 0x00u;
    i2c.I2C_Ack                 = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_Init(I2C1, &i2c);
    I2C_Cmd(I2C1, ENABLE);

    MPU_WriteReg(MPU_PWR_MGMT_1, 0x80);   /* 复位 */
    MPU_Delay_ms(100u);
    MPU_WriteReg(MPU_PWR_MGMT_1, 0x01);    /* 时钟选 X 陀螺 */
    MPU_WriteReg(MPU_GYRO_CONFIG, 0x00);   /* 陀螺 ±250°/s  */
    MPU_WriteReg(MPU_ACCEL_CONFIG, 0x00);  /* 加速度 ±2g    */
    MPU_WriteReg(MPU_SMPLRT_DIV,  0x7F);   /* 采样率 100Hz  */
    MPU_WriteReg(MPU_CONFIG,      0x03);  /* DLPF 滤波     */
}

uint8_t MPU6050_ReadData(MPU6050_Data * data)
{
    uint8_t  buf[14];
    int16_t  ax, ay, az, gx, gy, gz;

    MPU_ReadBuffer(MPU_ACCEL_XOUT_H, buf, 14u);

    ax = (int16_t)((buf[0]  << 8) | buf[1]);
    ay = (int16_t)((buf[2]  << 8) | buf[3]);
    az = (int16_t)((buf[4]  << 8) | buf[5]);
    gx = (int16_t)((buf[8]  << 8) | buf[9]);
    gy = (int16_t)((buf[10] << 8) | buf[11]);
    gz = (int16_t)((buf[12] << 8) | buf[13]);

    /* ±2g 灵敏度 16384 LSB/g；±250°/s 灵敏度 131 LSB/(°/s) */
    data->ax = ax / 16384.0f;
    data->ay = ay / 16384.0f;
    data->az = az / 16384.0f;
    data->gx = gx / 131.0f;
    data->gy = gy / 131.0f;
    data->gz = gz / 131.0f;

    return 1u;
}
