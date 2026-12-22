/**
  ******************************************************************************
  * @file    lcd.c
  * @brief   野火指南者 ILI9341 240x320 RGB565  FSMC 16bit 裸写驱动
  *          不依赖 emWin，直接写控制器命令/数据。
  ******************************************************************************
  */

#include "lcd.h"
#include "lcd_font.h"

/* FSMC 映射地址 */
#define LCD_CMD_ADDR   (*(volatile uint16_t *)0x60000000)
#define LCD_DATA_ADDR  (*(volatile uint16_t *)0x60020000)

/* ------------------------------------------------------------------ */
/*  简易延时（72MHz 粗调，仅用于上电时序）                              */
/* ------------------------------------------------------------------ */
static void LCD_Delay_ms(uint32_t ms)
{
    uint32_t i, j;
    for (i = 0u; i < ms; i++)
    {
        for (j = 0u; j < 7200u; j++) { ; }
    }
}

/* ------------------------------------------------------------------ */
/*  底层命令 / 数据写入                                                 */
/* ------------------------------------------------------------------ */
static void LCD_WriteCmd(uint16_t cmd)
{
    LCD_CMD_ADDR = cmd;
}

static void LCD_WriteData(uint16_t data)
{
    LCD_DATA_ADDR = data;
}

/* 设置写窗口（x1,y1）~（x2,y2），随后连续写 RAM */
static void LCD_SetWindow(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
    LCD_WriteCmd(0x2Au);                       /* CASET 列地址 */
    LCD_WriteData(x1 >> 8);
    LCD_WriteData(x1 & 0xFFu);
    LCD_WriteData(x2 >> 8);
    LCD_WriteData(x2 & 0xFFu);

    LCD_WriteCmd(0x2Bu);                       /* RASET 行地址 */
    LCD_WriteData(y1 >> 8);
    LCD_WriteData(y1 & 0xFFu);
    LCD_WriteData(y2 >> 8);
    LCD_WriteData(y2 & 0xFFu);

    LCD_WriteCmd(0x2Cu);                       /* RAMWR 写显存 */
}

/* ------------------------------------------------------------------ */
/*  GPIO 初始化：FSMC 总线复用推挽 + 复位/背光                         */
/* ------------------------------------------------------------------ */
static void LCD_GPIO_Init(void)
{
    GPIO_InitTypeDef gi;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD |
                           RCC_APB2Periph_GPIOE, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_FSMC, ENABLE);

    gi.GPIO_Speed = GPIO_Speed_50MHz;
    gi.GPIO_Mode  = GPIO_Mode_AF_PP;

    /* GPIOD：D2 D3 RD WR CS D13 D14 D15 RS 复用推挽 */
    gi.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_4 | GPIO_Pin_5 |
                  GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 |
                  GPIO_Pin_11 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOD, &gi);

    /* GPIOE：D4~D12 复用推挽 */
    gi.GPIO_Pin = GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 |
                  GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 |
                  GPIO_Pin_15;
    GPIO_Init(GPIOE, &gi);

    /* RST = PE1 推挽输出 */
    gi.GPIO_Mode = GPIO_Mode_Out_PP;
    gi.GPIO_Pin  = GPIO_Pin_1;
    GPIO_Init(GPIOE, &gi);

    /* BL = PD12 推挽输出 */
    gi.GPIO_Pin  = GPIO_Pin_12;
    GPIO_Init(GPIOD, &gi);

    /* 硬件复位 LCD */
    GPIO_ResetBits(GPIOE, GPIO_Pin_1);
    LCD_Delay_ms(10u);
    GPIO_SetBits(GPIOE, GPIO_Pin_1);
    LCD_Delay_ms(10u);

    /* 背光打开（低电平点亮） */
    GPIO_ResetBits(GPIOD, GPIO_Pin_12);
}

/* ------------------------------------------------------------------ */
/*  FSMC 时序初始化                                                    */
/* ------------------------------------------------------------------ */
static void LCD_FSMC_Init(void)
{
    FSMC_NORSRAMInitTypeDef        fsmc;
    FSMC_NORSRAMTimingInitTypeDef  timing;

    timing.FSMC_AddressSetupTime       = 0x0Fu;
    timing.FSMC_AddressHoldTime        = 0x00u;
    timing.FSMC_DataSetupTime          = 0x0Fu;
    timing.FSMC_BusTurnAroundDuration  = 0x00u;
    timing.FSMC_CLKDivision            = 0x02u;
    timing.FSMC_DataLatency            = 0x00u;
    timing.FSMC_AccessMode             = FSMC_AccessMode_A;

    fsmc.FSMC_Bank               = FSMC_Bank1_NORSRAM1;
    fsmc.FSMC_DataAddressMux     = FSMC_DataAddressMux_Disable;
    fsmc.FSMC_MemoryType         = FSMC_MemoryType_SRAM;
    fsmc.FSMC_MemoryDataWidth    = FSMC_MemoryDataWidth_16b;
    fsmc.FSMC_BurstAccessMode     = FSMC_BurstAccessMode_Disable;
    fsmc.FSMC_AsynchronousWait   = FSMC_AsynchronousWait_Disable;
    fsmc.FSMC_WaitSignalPolarity = FSMC_WaitSignalPolarity_Low;
    fsmc.FSMC_WrapMode           = FSMC_WrapMode_Disable;
    fsmc.FSMC_WaitSignalActive   = FSMC_WaitSignalActive_BeforeWaitState;
    fsmc.FSMC_WriteOperation     = FSMC_WriteOperation_Enable;
    fsmc.FSMC_WaitSignal         = FSMC_WaitSignal_Disable;
    fsmc.FSMC_ExtendedMode       = FSMC_ExtendedMode_Disable;
    fsmc.FSMC_WriteBurst         = FSMC_WriteBurst_Disable;
    fsmc.FSMC_ReadWriteTimingStruct = &timing;
    fsmc.FSMC_WriteTimingStruct     = &timing;

    FSMC_NORSRAMInit(&fsmc);
    FSMC_NORSRAMCmd(FSMC_Bank1_NORSRAM1, ENABLE);
}

/* ------------------------------------------------------------------ */
/*  ILI9341 上电初始化序列（RGB565 16bit 并口）                        */
/* ------------------------------------------------------------------ */
static void LCD_ILI9341_Init(void)
{
    LCD_WriteCmd(0x01u);                 /* 软件复位 */
    LCD_Delay_ms(120u);

    LCD_WriteCmd(0x11u);                 /* 退出睡眠 */
    LCD_Delay_ms(120u);

    LCD_WriteCmd(0x36u);                 /* MADCTL 内存访问方向 */
    LCD_WriteData(0x00u);

    LCD_WriteCmd(0x3Au);                 /* 像素格式：16bit RGB565 */
    LCD_WriteData(0x05u);

    LCD_WriteCmd(0x21u);                 /* 反显开启 */

    LCD_WriteCmd(0x29u);                 /* 显示开启 */
    LCD_Delay_ms(20u);
}

/* ------------------------------------------------------------------ */
/*  对外接口                                                           */
/* ------------------------------------------------------------------ */
void LCD_Init(void)
{
    LCD_GPIO_Init();
    LCD_FSMC_Init();
    LCD_ILI9341_Init();
    LCD_Clear(LCD_BLACK);
}

void LCD_Clear(uint16_t color)
{
    uint32_t n = (uint32_t)LCD_W * LCD_H;
    LCD_SetWindow(0, 0, LCD_W - 1u, LCD_H - 1u);
    while (n-- > 0u)
    {
        LCD_WriteData(color);
    }
}

void LCD_DrawPoint(uint16_t x, uint16_t y, uint16_t color)
{
    if (x >= LCD_W || y >= LCD_H) { return; }
    LCD_SetWindow(x, y, x, y);
    LCD_WriteData(color);
}

void LCD_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg)
{
    const uint16_t * g;
    uint8_t row, col;

    if (ch < 0x20 || ch > 0x7E) { ch = ' '; }
    g = &ASCII_Font[(uint16_t)(ch - 0x20) * 24u];

    for (row = 0u; row < 24u; row++)
    {
        if ((y + row) >= LCD_H) { break; }
        LCD_SetWindow(x, y + row, x + 15u, y + row);
        for (col = 0u; col < 16u; col++)
        {
            LCD_WriteData(((g[row] >> col) & 0x01u) ? fg : bg);
        }
    }
}

void LCD_DrawString(uint16_t x, uint16_t y, const char * str,
                    uint16_t fg, uint16_t bg)
{
    while (*str != '\0')
    {
        LCD_DrawChar(x, y, *str, fg, bg);
        x += 16u;
        str++;
    }
}

void LCD_ShowNum(uint16_t x, uint16_t y, uint32_t num, uint8_t len,
                 uint16_t fg, uint16_t bg)
{
    uint8_t  i, k;
    uint32_t divisor;

    for (i = 0u; i < len; i++)
    {
        divisor = 1u;
        for (k = 0u; k < (len - 1u - i); k++) { divisor *= 10u; }
        LCD_DrawChar(x, y, (char)('0' + (num / divisor) % 10u), fg, bg);
        x += 16u;
    }
}

void LCD_ShowFloat(uint16_t x, uint16_t y, float v, uint8_t intlen,
                   uint8_t fract, uint16_t fg, uint16_t bg)
{
    uint32_t scale = 1u;
    uint8_t  i;
    uint32_t scaled, intpart, frac;

    if (v < 0.0f)
    {
        LCD_DrawChar(x, y, '-', fg, bg);
        x += 16u;
        v = -v;
    }

    for (i = 0u; i < fract; i++) { scale *= 10u; }

    scaled  = (uint32_t)(v * (float)scale + 0.5f);
    intpart = scaled / scale;
    frac    = scaled % scale;

    LCD_ShowNum(x, y, intpart, intlen, fg, bg);
    x += 16u * intlen;

    LCD_DrawChar(x, y, '.', fg, bg);
    x += 16u;

    LCD_ShowNum(x, y, frac, fract, fg, bg);
}

void LCD_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    uint32_t n;

    if (w == 0u || h == 0u || x >= LCD_W || y >= LCD_H) { return; }
    if ((uint32_t)x + w > LCD_W) { w = (uint16_t)(LCD_W - x); }
    if ((uint32_t)y + h > LCD_H) { h = (uint16_t)(LCD_H - y); }

    LCD_SetWindow(x, y, (uint16_t)(x + w - 1u), (uint16_t)(y + h - 1u));
    n = (uint32_t)w * h;
    while (n-- > 0u)
    {
        LCD_WriteData(color);
    }
}

void LCD_DrawRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    if (w == 0u || h == 0u) { return; }
    LCD_FillRect(x, y, w, 1u, color);
    LCD_FillRect(x, (uint16_t)(y + h - 1u), w, 1u, color);
    LCD_FillRect(x, y, 1u, h, color);
    LCD_FillRect((uint16_t)(x + w - 1u), y, 1u, h, color);
}
