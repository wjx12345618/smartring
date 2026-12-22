/**
  ******************************************************************************
  * @file    mpu6050.c
  * @brief   野火指南者 MPU6050 软件模拟 I2C 驱动（参考现场可运行例程写法）
  *
  *          SCL = PB6, SDA = PB7, 开漏输出, 释放为高, 由模块自带 4.7K 上拉
  *          上电先探测 WHO_AM_I(0x75), 依次尝试 0x68 / 0x69 两个地址
  ******************************************************************************
  */

#include "mpu6050.h"

#define MPU_WHO_AM_I        0x75u
#define MPU_PWR_MGMT_1      0x6Bu
#define MPU_SMPLRT_DIV      0x19u
#define MPU_CONFIG          0x1Au
#define MPU_GYRO_CONFIG     0x1Bu
#define MPU_ACCEL_CONFIG    0x1Cu
#define MPU_INT_ENABLE      0x38u
#define MPU_ACCEL_XOUT_H    0x3Bu

static uint8_t s_mpu_addr = 0x68u;

/* bu.c 中的 1ms 节拍 */
extern volatile uint32_t g_tick_ms;

/* ------------------------------ 内部延时 ---------------------------- */
static void MPU_Delay_ms(uint32_t ms)
{
    uint32_t start = g_tick_ms;
    while ((uint32_t)(g_tick_ms - start) < ms) { ; }
}

static void MPU_I2C_Delay(void)
{
    volatile uint8_t i = 30u;
    while (i-- > 0u) { ; }
}

/* ------------------------------ 引脚宏 ------------------------------ */
#define MPU_SCL_H()      GPIO_SetBits(GPIOB, GPIO_Pin_6)
#define MPU_SCL_L()      GPIO_ResetBits(GPIOB, GPIO_Pin_6)
#define MPU_SDA_H()      GPIO_SetBits(GPIOB, GPIO_Pin_7)
#define MPU_SDA_L()      GPIO_ResetBits(GPIOB, GPIO_Pin_7)
#define MPU_SDA_READ()   GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_7)

/* ------------------------------ 软件 I2C ---------------------------- */
static void MPU_I2C_Init(void)
{
    GPIO_InitTypeDef gi;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_SetBits(GPIOB, GPIO_Pin_6 | GPIO_Pin_7);

    gi.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
    gi.GPIO_Mode  = GPIO_Mode_Out_OD;
    gi.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gi);

    GPIO_SetBits(GPIOB, GPIO_Pin_6 | GPIO_Pin_7);
}

/* 总线恢复：若 SDA 被从机拉死，补 9 个 SCL 时钟再发 STOP */
static void MPU_I2C_Recover(void)
{
    uint8_t i;

    MPU_SDA_H();
    for (i = 0u; i < 9u; i++)
    {
        MPU_SCL_H();
        MPU_I2C_Delay();
        MPU_SCL_L();
        MPU_I2C_Delay();
    }
    MPU_SDA_L();
    MPU_I2C_Delay();
    MPU_SCL_H();
    MPU_I2C_Delay();
    MPU_SDA_H();
    MPU_I2C_Delay();
}

static void MPU_I2C_Start(void)
{
    MPU_SDA_H();
    MPU_SCL_H();
    MPU_I2C_Delay();
    MPU_SDA_L();
    MPU_I2C_Delay();
    MPU_SCL_L();
    MPU_I2C_Delay();
}

static void MPU_I2C_Stop(void)
{
    MPU_SDA_L();
    MPU_I2C_Delay();
    MPU_SCL_H();
    MPU_I2C_Delay();
    MPU_SDA_H();
    MPU_I2C_Delay();
}

/* 返回 1 表示收到 ACK，0 表示无应答 */
static uint8_t MPU_I2C_WriteByte(uint8_t data)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0u; i < 8u; i++)
    {
        if ((data & 0x80u) != 0u)
        {
            MPU_SDA_H();
        }
        else
        {
            MPU_SDA_L();
        }
        data <<= 1;
        MPU_I2C_Delay();
        MPU_SCL_H();
        MPU_I2C_Delay();
        MPU_SCL_L();
    }

    /* 第 9 个时钟读取 ACK */
    MPU_SDA_H();
    MPU_I2C_Delay();
    MPU_SCL_H();
    MPU_I2C_Delay();
    ack = (MPU_SDA_READ() == Bit_RESET) ? 1u : 0u;
    MPU_SCL_L();
    MPU_I2C_Delay();

    return ack;
}

static uint8_t MPU_I2C_ReadByte(uint8_t send_ack)
{
    uint8_t i;
    uint8_t value = 0u;

    MPU_SDA_H();
    for (i = 0u; i < 8u; i++)
    {
        value <<= 1;
        MPU_SCL_H();
        MPU_I2C_Delay();
        if (MPU_SDA_READ() != Bit_RESET)
        {
            value |= 1u;
        }
        MPU_SCL_L();
        MPU_I2C_Delay();
    }

    if (send_ack != 0u)
    {
        MPU_SDA_L();
    }
    else
    {
        MPU_SDA_H();
    }
    MPU_I2C_Delay();
    MPU_SCL_H();
    MPU_I2C_Delay();
    MPU_SCL_L();
    MPU_I2C_Delay();
    MPU_SDA_H();

    return value;
}

static uint8_t MPU_WriteReg(uint8_t reg, uint8_t value)
{
    uint8_t ok = 1u;

    MPU_I2C_Start();
    if (MPU_I2C_WriteByte((uint8_t)(s_mpu_addr << 1)) == 0u)
    {
        ok = 0u;
    }
    if ((ok != 0u) && (MPU_I2C_WriteByte(reg) == 0u))
    {
        ok = 0u;
    }
    if ((ok != 0u) && (MPU_I2C_WriteByte(value) == 0u))
    {
        ok = 0u;
    }
    MPU_I2C_Stop();
    return ok;
}

static uint8_t MPU_ReadRegs(uint8_t reg, uint8_t * buf, uint8_t len)
{
    uint8_t i;

    MPU_I2C_Start();
    if (MPU_I2C_WriteByte((uint8_t)(s_mpu_addr << 1)) == 0u)
    {
        MPU_I2C_Stop();
        return 0u;
    }
    if (MPU_I2C_WriteByte(reg) == 0u)
    {
        MPU_I2C_Stop();
        return 0u;
    }

    MPU_I2C_Start();
    if (MPU_I2C_WriteByte((uint8_t)((s_mpu_addr << 1) | 1u)) == 0u)
    {
        MPU_I2C_Stop();
        return 0u;
    }

    for (i = 0u; i < len; i++)
    {
        buf[i] = MPU_I2C_ReadByte((uint8_t)(((i + 1u) < len) ? 1u : 0u));
    }
    MPU_I2C_Stop();
    return 1u;
}

/* ------------------------------ 对外接口 ---------------------------- */
uint8_t MPU6050_Init(void)
{
    uint8_t who = 0u;

    MPU_I2C_Init();
    MPU_I2C_Recover();

    /* 先按 AD0 接地 (0x68) 探测, 再试 AD0 接高 (0x69) */
    s_mpu_addr = 0x68u;
    if ((MPU_ReadRegs(MPU_WHO_AM_I, &who, 1u) == 0u) || (who != 0x68u))
    {
        s_mpu_addr = 0x69u;
        if ((MPU_ReadRegs(MPU_WHO_AM_I, &who, 1u) == 0u) || (who != 0x68u))
        {
            return 0u;
        }
    }

    /* 复位芯片, 等待复位完成 */
    if (MPU_WriteReg(MPU_PWR_MGMT_1, 0x80u) == 0u)
    {
        return 0u;
    }
    MPU_Delay_ms(100u);

    /* 唤醒, 时钟选 X 轴陀螺仪 PLL */
    if (MPU_WriteReg(MPU_PWR_MGMT_1, 0x01u) == 0u)
    {
        return 0u;
    }
    MPU_WriteReg(MPU_SMPLRT_DIV, 0x09u);   /* 100Hz 采样率 */
    MPU_WriteReg(MPU_CONFIG,     0x03u);   /* DLPF 约 44Hz */
    MPU_WriteReg(MPU_GYRO_CONFIG, 0x08u);  /* 陀螺 ±500dps */
    MPU_WriteReg(MPU_ACCEL_CONFIG, 0x00u); /* 加速度 ±2g, 16384 LSB/g */
    MPU_WriteReg(MPU_INT_ENABLE, 0x00u);   /* 关闭 INT */
    MPU_Delay_ms(10u);

    /* 确认已退出 SLEEP */
    if (MPU_ReadRegs(MPU_PWR_MGMT_1, &who, 1u) == 0u)
    {
        return 0u;
    }
    if ((who & 0x40u) != 0u)
    {
        return 0u;
    }
    return 1u;
}

uint8_t MPU6050_ReadAccel(int16_t * ax, int16_t * ay, int16_t * az)
{
    uint8_t buf[6];

    if (MPU_ReadRegs(MPU_ACCEL_XOUT_H, buf, 6u) == 0u)
    {
        return 0u;
    }

    *ax = (int16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);
    *ay = (int16_t)(((uint16_t)buf[2] << 8) | (uint16_t)buf[3]);
    *az = (int16_t)(((uint16_t)buf[4] << 8) | (uint16_t)buf[5]);
    return 1u;
}
