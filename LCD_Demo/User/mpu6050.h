/**
  ******************************************************************************
  * @file    mpu6050.h
  * @brief   野火指南者 MPU6050 六轴模块 硬件 I2C1 驱动
  *
  *          外接模块接线（I2C1 总线与 EEPROM 共用，地址不冲突）：
  *            VCC -> 3.3V
  *            GND -> GND
  *            SCL -> PB6 (I2C1_SCL)
  *            SDA -> PB7 (I2C1_SDA)
  *            AD0 -> GND  (7 位地址 0x68)
  ******************************************************************************
  */

#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"

/* 六轴数据 */
typedef struct
{
    float ax;               /* 加速度 X，单位 g  */
    float ay;               /* 加速度 Y，单位 g  */
    float az;               /* 加速度 Z，单位 g  */
    float gx;               /* 陀螺仪 X，单位 °/s */
    float gy;               /* 陀螺仪 Y，单位 °/s */
    float gz;               /* 陀螺仪 Z，单位 °/s */
} MPU6050_Data;

/* 初始化 I2C1 与 MPU6050 */
void MPU6050_Init(void);

/* 读取六轴数据；返回 1=成功，0=失败 */
uint8_t MPU6050_ReadData(MPU6050_Data * data);

#endif /* __MPU6050_H */
