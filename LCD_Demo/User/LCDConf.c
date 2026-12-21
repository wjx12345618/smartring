/**
  ******************************************************************************
  * @file    LCDConf.c
  * @brief   野火指南者 STM32F103VET6  ILI9341 240x320 RGB565 16bit FSMC 并口
  *          emWin FlexColor 驱动对接层（无全屏显存，直接写控制器）。
  *
  *          FSMC Bank1 NOR/PSRAM1 (NE1=PD7)，基地址 0x60000000
  *            RS = FSMC_A16 = PD11
  *            命令口地址 0x60000000 (A16=0)
  *            数据口地址 0x60020000 (A16=1)
  *
  *          16 位数据线：
  *            D0=PD14 D1=PD15 D2=PD0  D3=PD1  D4=PE7  D5=PE8  D6=PE9  D7=PE10
  *            D8=PE11 D9=PE12 D10=PE13 D11=PE14 D12=PE15 D13=PD8 D14=PD9 D15=PD10
  *          控制：RD=PD4 WR=PD5 BL=PD12 RST=PE1
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "GUI.h"
#include "GUIDRV_FlexColor.h"

/* 物理分辨率：野火指南者 2.8 寸 ILI9341 */
#define XSIZE_PHYS   240
#define YSIZE_PHYS   320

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
        for (j = 0u; j < 7200u; j++)
        {
            ;
        }
    }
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

    /* 背光打开 */
    GPIO_SetBits(GPIOD, GPIO_Pin_12);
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
    fsmc.FSMC_DataAddressMux    = FSMC_DataAddressMux_Disable;
    fsmc.FSMC_MemoryType         = FSMC_MemoryType_SRAM;
    fsmc.FSMC_MemoryDataWidth    = FSMC_MemoryDataWidth_16b;
    fsmc.FSMC_BurstAccessMode    = FSMC_BurstAccessMode_Disable;
    fsmc.FSMC_AsynchronousWait  = FSMC_AsynchronousWait_Disable;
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
    LCD_CMD_ADDR = 0x01u;                 /* 软件复位 */
    LCD_Delay_ms(120u);

    LCD_CMD_ADDR = 0x11u;                 /* 退出睡眠 */
    LCD_Delay_ms(120u);

    LCD_CMD_ADDR = 0x36u;                 /* MADCTL 内存访问方向 */
    LCD_DATA_ADDR = 0x00u;

    LCD_CMD_ADDR = 0x3Au;                 /* 像素格式：16bit RGB565 */
    LCD_DATA_ADDR = 0x05u;

    LCD_CMD_ADDR = 0x21u;                 /* 反显开启 */

    LCD_CMD_ADDR = 0x29u;                 /* 显示开启 */
    LCD_Delay_ms(20u);
}

/* ------------------------------------------------------------------ */
/*  FlexColor 硬件回调接口（16bit）                                    */
/* ------------------------------------------------------------------ */
static void LCD_Write16_A0(U16 Data)
{
    LCD_CMD_ADDR = Data;
}

static void LCD_Write16_A1(U16 Data)
{
    LCD_DATA_ADDR = Data;
}

static void LCD_WriteM16_A1(U16 * pData, int NumItems)
{
    while (NumItems-- > 0)
    {
        LCD_DATA_ADDR = *pData++;
    }
}

static void LCD_ReadM16_A1(U16 * pData, int NumItems)
{
    while (NumItems-- > 0)
    {
        *pData++ = LCD_DATA_ADDR;
    }
}

/* ------------------------------------------------------------------ */
/*  emWin 配置入口                                                      */
/* ------------------------------------------------------------------ */
void LCD_X_Config(void)
{
    GUI_DEVICE    * pDevice;
    GUI_PORT_API    PortAPI;

    pDevice = GUI_DEVICE_CreateAndLink(GUIDRV_FLEXCOLOR, GUICC_565, 0, 0);

    LCD_SetSizeEx (0, XSIZE_PHYS, YSIZE_PHYS);
    LCD_SetVSizeEx(0, XSIZE_PHYS, YSIZE_PHYS);

    PortAPI.pfWrite16_A0   = LCD_Write16_A0;
    PortAPI.pfWrite16_A1   = LCD_Write16_A1;
    PortAPI.pfWriteM16_A1  = LCD_WriteM16_A1;
    PortAPI.pfReadM16_A1   = LCD_ReadM16_A1;

    GUIDRV_FlexColor_SetFunc(pDevice, &PortAPI,
                             GUIDRV_FLEXCOLOR_F66708,
                             GUIDRV_FLEXCOLOR_M16C0B16);
}

int LCD_X_DisplayDriver(unsigned LayerIndex, unsigned Cmd, void * pData)
{
    int r = 0;

    switch (Cmd)
    {
        case LCD_X_INITCONTROLLER:
            LCD_GPIO_Init();
            LCD_FSMC_Init();
            LCD_ILI9341_Init();
            break;

        default:
            r = -1;
            break;
    }
    return r;
}
