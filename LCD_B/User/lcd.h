/**
  ******************************************************************************
  * @file    lcd.h
  * @brief   野火指南者 ILI9341 240x320 RGB565  FSMC 16bit 裸写驱动
  *          不依赖 emWin，直接写控制器命令/数据。
  *
  *          FSMC Bank1 NOR/PSRAM1 (NE1=PD7)，基地址 0x60000000
  *            RS = FSMC_A16 = PD11
  *            命令口 0x60000000 (A16=0)
  *            数据口 0x60020000 (A16=1)
  *
  *          16 位数据线：
  *            D0=PD14 D1=PD15 D2=PD0  D3=PD1  D4=PE7  D5=PE8  D6=PE9  D7=PE10
  *            D8=PE11 D9=PE12 D10=PE13 D11=PE14 D12=PE15 D13=PD8 D14=PD9 D15=PD10
  *          控制：RD=PD4 WR=PD5 BL=PD12 RST=PE1
  ******************************************************************************
  */

#ifndef __LCD_H
#define __LCD_H

#include "stm32f10x.h"

#define LCD_W   240u
#define LCD_H   320u

/* RGB565 常用颜色 */
#define LCD_WHITE    0xFFFFu
#define LCD_BLACK    0x0000u
#define LCD_RED      0xF800u
#define LCD_GREEN    0x07E0u
#define LCD_BLUE     0x001Fu
#define LCD_YELLOW   0xFFE0u
#define LCD_CYAN     0x07FFu
#define LCD_MAGENTA  0xF81Fu

/* 初始化 LCD（GPIO + FSMC + ILI9341 上电序列） */
void LCD_Init(void);

/* 整屏填充颜色 */
void LCD_Clear(uint16_t color);

/* 画一个点 */
void LCD_DrawPoint(uint16_t x, uint16_t y, uint16_t color);

/* 在 (x,y) 显示一个 ASCII 字符（16x24） */
void LCD_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg);

/* 在 (x,y) 显示字符串 */
void LCD_DrawString(uint16_t x, uint16_t y, const char * str, uint16_t fg, uint16_t bg);

/* 显示无符号整数，固定 len 位（前导补 0） */
void LCD_ShowNum(uint16_t x, uint16_t y, uint32_t num, uint8_t len,
                 uint16_t fg, uint16_t bg);

/* 显示浮点数；intlen=整数位数，fract=小数位数；自动处理负号 */
void LCD_ShowFloat(uint16_t x, uint16_t y, float v, uint8_t intlen,
                   uint8_t fract, uint16_t fg, uint16_t bg);

/* 填充矩形 / 画矩形边框 */
void LCD_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void LCD_DrawRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);

#endif /* __LCD_H */
