/**
  ******************************************************************************
  * @file    xpt2046.h
  * @brief   野火指南者 3.2 寸触摸屏 XPT2046（兼容 ADS7846）GPIO 模拟 SPI 驱动
  *
  *          引脚（依原理图 2020-05-06 第 4 页 JP8 液晶接口）：
  *            TP_CLK  = PE0   输出 (DCLK)
  *            TP_DIN  = PE2   输出 (MOSI, DIN)
  *            TP_DOUT = PE3   输入 (MISO, DOUT)
  *            TP_CS   = PD13  输出 (CS#)
  *            TP_IRQ  = PE4   输入 (PENIRQ)
  ******************************************************************************
  */

#ifndef __XPT2046_H
#define __XPT2046_H

#include "stm32f10x.h"

/* 屏幕分辨率，与 LCDConf.c 保持一致 */
#define TP_X_SIZE   240u
#define TP_Y_SIZE   320u

/* 初始化触摸引脚 */
void TP_Init(void);

/* 读取一次触摸坐标；返回 1=有触摸，坐标已映射到屏幕像素；0=无触摸 */
uint8_t TP_GetPoint(uint16_t * px, uint16_t * py);

#endif /* __XPT2046_H */
