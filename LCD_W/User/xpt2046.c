/**
  ******************************************************************************
  * @file    xpt2046.c
  * @brief   野火指南者 XPT2046（兼容 ADS7846）GPIO 模拟 SPI 触摸驱动
  ******************************************************************************
  */

#include "xpt2046.h"

/* ------------------------------ 引脚操作宏 --------------------------- */
#define TP_CLK_HIGH()    GPIO_SetBits(GPIOE, GPIO_Pin_0)
#define TP_CLK_LOW()     GPIO_ResetBits(GPIOE, GPIO_Pin_0)
#define TP_DIN_HIGH()    GPIO_SetBits(GPIOE, GPIO_Pin_2)
#define TP_DIN_LOW()     GPIO_ResetBits(GPIOE, GPIO_Pin_2)
#define TP_CS_HIGH()     GPIO_SetBits(GPIOD, GPIO_Pin_13)
#define TP_CS_LOW()      GPIO_ResetBits(GPIOD, GPIO_Pin_13)
#define TP_DOUT_READ()   GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_3)
#define TP_IRQ_READ()    GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_4)

/* 通道命令字：X=AIN[1]，Y=AIN[5]，12bit 单端模式 */
#define TP_CMD_X    0x90u
#define TP_CMD_Y    0xD0u

#define TP_SAMPLE   3u          /* 通道采样次数，取平均去抖 */

/* ------------------------------ 内部函数 ---------------------------- */
static void TP_Delay(void)
{
    volatile uint8_t i;
    for (i = 0u; i < 4u; i++) { ; }
}

/* 发送命令字并读取 12bit ADC 结果 */
static uint16_t TP_ReadChan(uint8_t cmd)
{
    uint8_t  i;
    uint16_t value = 0u;

    TP_CS_LOW();

    /* 发 8bit 命令，MSB 在前 */
    for (i = 0u; i < 8u; i++)
    {
        TP_CLK_LOW();
        if ((cmd & 0x80u) != 0u) { TP_DIN_HIGH(); } else { TP_DIN_LOW(); }
        cmd <<= 1;
        TP_CLK_HIGH();
    }

    /* 读 12bit 转换结果，MSB 在前 */
    for (i = 0u; i < 12u; i++)
    {
        value <<= 1;
        TP_CLK_LOW();
        TP_CLK_HIGH();
        TP_Delay();
        if (TP_DOUT_READ() != 0u) { value |= 1u; }
    }

    TP_CS_HIGH();
    return value;
}

/* 多次采样取平均 */
static uint16_t TP_ReadAvg(uint8_t cmd)
{
    uint8_t  i;
    uint32_t sum = 0u;

    for (i = 0u; i < TP_SAMPLE; i++)
    {
        sum += TP_ReadChan(cmd);
    }
    return (uint16_t)(sum / TP_SAMPLE);
}

/* ------------------------------ 对外接口 ---------------------------- */
void TP_Init(void)
{
    GPIO_InitTypeDef gi;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE |
                           RCC_APB2Periph_GPIOD, ENABLE);

    /* CLK / CS / DIN 推挽输出 */
    gi.GPIO_Speed = GPIO_Speed_50MHz;
    gi.GPIO_Mode  = GPIO_Mode_Out_PP;
    gi.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_2;
    GPIO_Init(GPIOE, &gi);

    gi.GPIO_Pin   = GPIO_Pin_13;
    GPIO_Init(GPIOD, &gi);

    /* DOUT / IRQ 浮空输入 */
    gi.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    gi.GPIO_Pin  = GPIO_Pin_3 | GPIO_Pin_4;
    GPIO_Init(GPIOE, &gi);

    TP_CS_HIGH();
}

uint8_t TP_GetPoint(uint16_t * px, uint16_t * py)
{
    uint16_t adc_x;
    uint16_t adc_y;
    uint16_t x, y;

    /* IRQ 高电平表示未按下 */
    if (TP_IRQ_READ() != 0u)
    {
        return 0u;
    }

    adc_x = TP_ReadAvg(TP_CMD_X);
    adc_y = TP_ReadAvg(TP_CMD_Y);

    /* 有效性判断：悬空时读数会接近满量程或跳变，剔除明显无效值 */
    if (adc_x < 50u || adc_x > 4000u || adc_y < 50u || adc_y > 4000u)
    {
        return 0u;
    }

    /* 线性映射到屏幕像素（未做触摸屏校准，上板若有偏移需校准） */
    x = (uint16_t)((uint32_t)adc_x * TP_X_SIZE / 4095u);
    y = (uint16_t)((uint32_t)adc_y * TP_Y_SIZE / 4095u);

    if (x >= TP_X_SIZE) { x = TP_X_SIZE - 1u; }
    if (y >= TP_Y_SIZE) { y = TP_Y_SIZE - 1u; }

    *px = x;
    *py = y;
    return 1u;
}
