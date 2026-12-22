/**
  ******************************************************************************
  * @file    shieryuew.c
  * @brief   野火指南者 STM32F103ZE  裸写 LCD 演示（版本 shieryuew）
  *
  *          在 shieryueq 基础上调整：
  *            1. 屏幕一直常驻显示温度/湿度，不再用按钮切换显示
  *            2. K2(PC13) 只管蜂鸣器开/关
  *            3. 触屏两个按钮 OFF / ON：控制系统(RGB 灯 + 蜂鸣器)总开关
  *                 OFF = 关闭，ON = 开启
  *            4. K1(PA0) 保留：切换 RGB 七色连续闪烁
  *            5. DHT11(PE6) 周期采集温湿度上屏
  *
  *          硬件引脚（依原理图 2020-05-06）：
  *            RGB  -> PB5(R) / PB0(G) / PB1(B)  共阳，低电平点亮
  *            BEEP -> PA8  NPN 高电平导通响
  *            DHT11 -> PE6
  *            K1 -> PA0  K2 -> PC13
  *            触摸 XPT2046: CLK=PE0 DIN=PE2 DOUT=PE3 CS=PD13 IRQ=PE4
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "lcd.h"
#include "xpt2046.h"
#include <string.h>

/* ------------------------------ 引脚定义 ------------------------------ */
#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PIN       GPIO_Pin_1
#define RGB_ALL_PIN     (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8

#define DHT11_PORT      GPIOE
#define DHT11_PIN       GPIO_Pin_6

/* ------------------------------ 常量 --------------------------------- */
#define COLOR_PERIOD_MS 500u
#define COLOR_NUM       7u
#define DHT_PERIOD_MS   1500u
#define GUI_REDRAW_MS   200u

#define CLR_R           0x01u
#define CLR_G           0x02u
#define CLR_B           0x04u

/* 触屏按钮区域 */
#define BTN_OFF_X       16u
#define BTN_ON_X        136u
#define BTN_Y           150u
#define BTN_W           88u
#define BTN_H           56u

static const uint8_t ColorTable[COLOR_NUM] =
{
    CLR_R,
    CLR_G,
    CLR_B,
    (uint8_t)(CLR_R | CLR_G),
    (uint8_t)(CLR_G | CLR_B),
    (uint8_t)(CLR_R | CLR_B),
    (uint8_t)(CLR_R | CLR_G | CLR_B)
};

/* ------------------------------ 全局变量 ----------------------------- */
static volatile uint32_t g_tick_ms = 0u;

static volatile uint8_t k1_flag   = 0u;

static uint8_t  g_temp = 0u;
static uint8_t  g_humi = 0u;

static uint8_t  lamp_on    = 0u;   /* K1 控制：RGB 七色循环开关 */
static uint8_t  color      = 0u;
static uint32_t last_color_ms = 0u;

static uint8_t  beep_on   = 0u;   /* K2 控制：蜂鸣器开关 */
static uint8_t  sys_on     = 1u;   /* 触屏按钮控制：RGB+蜂鸣总开关，默认开 */

static uint16_t tp_x = 0u;
static uint16_t tp_y = 0u;
static uint8_t  tp_down = 0u;
static uint8_t  tp_last = 0u;

/* ------------------------------ 延时 --------------------------------- */
static void Delay_us(uint32_t us)
{
    volatile uint32_t i;
    while (us--)
    {
        for (i = 0u; i < 64u; i++) { ; }
    }
}

static void Delay_ms(uint32_t ms)
{
    uint32_t start = g_tick_ms;
    while ((g_tick_ms - start) < ms) { ; }
}

/* ------------------------------ SysTick ----------------------------- */
void SysTick_Handler(void)
{
    g_tick_ms++;
}

/* ------------------------------ RGB / 蜂鸣器 ------------------------- */
static void RGB_Show(uint8_t color)
{
    uint16_t set_mask  = 0u;
    uint16_t clr_mask  = 0u;

    if ((color & CLR_R) != 0u) { clr_mask |= RGB_R_PIN; } else { set_mask |= RGB_R_PIN; }
    if ((color & CLR_G) != 0u) { clr_mask |= RGB_G_PIN; } else { set_mask |= RGB_G_PIN; }
    if ((color & CLR_B) != 0u) { clr_mask |= RGB_B_PIN; } else { set_mask |= RGB_B_PIN; }

    GPIO_SetBits(RGB_PORT, set_mask);
    GPIO_ResetBits(RGB_PORT, clr_mask);
}

static void BEEP_Set(uint8_t on)
{
    if (on != 0u)
    {
        GPIO_SetBits(BEEP_PORT, BEEP_PIN);
    }
    else
    {
        GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
    }
}

/* ------------------------------ GPIO 初始化 -------------------------- */
static void GPIO_Config(void)
{
    GPIO_InitTypeDef gi;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB, ENABLE);

    gi.GPIO_Pin   = RGB_ALL_PIN;
    gi.GPIO_Mode  = GPIO_Mode_Out_PP;
    gi.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &gi);
    GPIO_SetBits(RGB_PORT, RGB_ALL_PIN);

    gi.GPIO_Pin = BEEP_PIN;
    GPIO_Init(BEEP_PORT, &gi);
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
}

/* ------------------------------ 按键外部中断 ------------------------ */
static void EXTI_Config(void)
{
    GPIO_InitTypeDef   gi;
    EXTI_InitTypeDef   ei;
    NVIC_InitTypeDef   nvi;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);

    gi.GPIO_Pin  = GPIO_Pin_0;
    gi.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(GPIOA, &gi);

    gi.GPIO_Pin = GPIO_Pin_13;
    GPIO_Init(GPIOC, &gi);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    ei.EXTI_Line    = EXTI_Line0;
    ei.EXTI_Mode    = EXTI_Mode_Interrupt;
    ei.EXTI_Trigger = EXTI_Trigger_Rising;
    ei.EXTI_LineCmd = ENABLE;
    EXTI_Init(&ei);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);
    ei.EXTI_Line = EXTI_Line13;
    EXTI_Init(&ei);

    nvi.NVIC_IRQChannel                   = EXTI0_IRQn;
    nvi.NVIC_IRQChannelPreemptionPriority = 2u;
    nvi.NVIC_IRQChannelSubPriority        = 0u;
    nvi.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvi);

    nvi.NVIC_IRQChannel = EXTI15_10_IRQn;
    NVIC_Init(&nvi);
}

/* K1：置标志，主循环切换 RGB 循环开关 */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        k1_flag = 1u;
        EXTI_ClearITPendingBit(EXTI_Line0);
    }
}

/* K2：只切换蜂鸣器开关（是否响由总开关 sys_on 决定） */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line13) != RESET)
    {
        beep_on = (uint8_t)(!beep_on);
        EXTI_ClearITPendingBit(EXTI_Line13);
    }
}

/* ------------------------------ DHT11 ------------------------------ */
static void DHT11_ModeOut(void)
{
    GPIO_InitTypeDef gi;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
    gi.GPIO_Pin   = DHT11_PIN;
    gi.GPIO_Mode  = GPIO_Mode_Out_PP;
    gi.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &gi);
}

static void DHT11_ModeIn(void)
{
    GPIO_InitTypeDef gi;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
    gi.GPIO_Pin  = DHT11_PIN;
    gi.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(DHT11_PORT, &gi);
}

static uint8_t DHT11_ReadByte(void)
{
    uint8_t  data = 0u;
    uint8_t  i;
    uint32_t timeout;

    for (i = 0u; i < 8u; i++)
    {
        data <<= 1;

        timeout = 100000u;
        while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 0u)
        {
            if (--timeout == 0u) { break; }
        }

        Delay_us(30u);
        if (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u)
        {
            data |= 1u;
        }

        timeout = 100000u;
        while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u)
        {
            if (--timeout == 0u) { break; }
        }
    }
    return data;
}

static uint8_t DHT11_Read(uint8_t * humi, uint8_t * temp)
{
    uint8_t  buf[5];
    uint8_t  i;
    uint32_t timeout;
    uint16_t sum;

    DHT11_ModeOut();
    GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
    Delay_ms(20u);
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);
    Delay_us(30u);
    DHT11_ModeIn();

    timeout = 100000u;
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u)
    {
        if (--timeout == 0u) { return 0u; }
    }
    timeout = 100000u;
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 0u)
    {
        if (--timeout == 0u) { return 0u; }
    }
    timeout = 100000u;
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u)
    {
        if (--timeout == 0u) { return 0u; }
    }

    for (i = 0u; i < 5u; i++)
    {
        buf[i] = DHT11_ReadByte();
    }

    sum = (uint16_t)buf[0] + buf[1] + buf[2] + buf[3];
    if ((sum & 0xFFu) != buf[4])
    {
        return 0u;
    }

    *humi = buf[0];
    *temp = buf[2];
    return 1u;
}

/* ------------------------------ 绘图辅助 ---------------------------- */
static void FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    uint16_t i, j;
    for (j = 0u; j < h; j++)
    {
        for (i = 0u; i < w; i++)
        {
            LCD_DrawPoint(x + i, y + j, color);
        }
    }
}

static void DrawRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    uint16_t i;
    for (i = 0u; i < w; i++)
    {
        LCD_DrawPoint(x + i, y, color);
        LCD_DrawPoint(x + i, y + h - 1u, color);
    }
    for (i = 0u; i < h; i++)
    {
        LCD_DrawPoint(x, y + i, color);
        LCD_DrawPoint(x + w - 1u, y + i, color);
    }
}

static void DrawButton(uint16_t x, const char * label, uint8_t active)
{
    uint16_t bg = active ? LCD_GREEN : 0x2020u;
    uint16_t fg = active ? LCD_BLACK : LCD_WHITE;
    uint16_t tx;

    FillRect(x, BTN_Y, BTN_W, BTN_H, bg);
    DrawRect(x, BTN_Y, BTN_W, BTN_H, fg);

    tx = x + (BTN_W - 16u * (uint16_t)strlen(label)) / 2u;
    LCD_DrawString(tx, BTN_Y + (BTN_H - 24u) / 2u, label, fg, bg);
}

/* ------------------------------ LCD 画面 ---------------------------- */
static void DrawScreen(void)
{
    LCD_Clear(LCD_BLACK);

    LCD_DrawString(16, 16, "DHT11 TEMP/HUMI", LCD_WHITE, LCD_BLACK);

    LCD_DrawString(16, 56, "TEMP:", LCD_WHITE, LCD_BLACK);
    LCD_ShowNum(88, 56, g_temp, 2, LCD_WHITE, LCD_BLACK);

    LCD_DrawString(16, 90, "HUMI:", LCD_WHITE, LCD_BLACK);
    LCD_ShowNum(88, 90, g_humi, 2, LCD_WHITE, LCD_BLACK);

    /* OFF / ON 触屏按钮：当前总开关状态对应的按钮高亮 */
    DrawButton(BTN_OFF_X, "OFF", sys_on == 0u);
    DrawButton(BTN_ON_X,  "ON",  sys_on != 0u);

    LCD_DrawString(16, 230, sys_on ? "SYS: ON" : "SYS: OFF", LCD_WHITE, LCD_BLACK);
}

/* ------------------------------ 触屏判断 ---------------------------- */
static uint8_t InRect(uint16_t px, uint16_t py, uint16_t x, uint16_t y,
                      uint16_t w, uint16_t h)
{
    return (px >= x && px < x + w && py >= y && py < y + h) ? 1u : 0u;
}

/* ------------------------------ 主程序 ----------------------------- */
int main(void)
{
    uint32_t last_dht_ms = 0u;
    uint32_t last_gui_ms = 0u;

    GPIO_Config();
    EXTI_Config();
    DHT11_ModeIn();

    SysTick_Config(SystemCoreClock / 1000u);

    RGB_Show(0u);
    BEEP_Set(0u);

    LCD_Init();
    TP_Init();

    while (1)
    {
        /* ---------- K1：切换 RGB 七色循环开关 ---------- */
        if (k1_flag != 0u)
        {
            k1_flag = 0u;
            lamp_on = (uint8_t)(!lamp_on);
            color   = 0u;
            last_color_ms = g_tick_ms;
            RGB_Show(lamp_on != 0u ? ColorTable[color] : 0u);
        }

        /* ---------- RGB 循环：总开关 sys_on 打开后才允许 ---------- */
        if ((sys_on != 0u) && (lamp_on != 0u))
        {
            if ((g_tick_ms - last_color_ms) >= COLOR_PERIOD_MS)
            {
                last_color_ms += COLOR_PERIOD_MS;
                color++;
                if (color >= COLOR_NUM) { color = 0u; }
                RGB_Show(ColorTable[color]);
            }
        }
        else
        {
            RGB_Show(0u);
        }

        /* ---------- DHT11 1.5s 周期采集 ---------- */
        if ((g_tick_ms - last_dht_ms) >= DHT_PERIOD_MS)
        {
            last_dht_ms = g_tick_ms;
            (void)DHT11_Read(&g_humi, &g_temp);
        }

        /* ---------- 触屏按钮：OFF 关 / ON 开（按下边沿触发） ---------- */
        tp_down = TP_GetPoint(&tp_x, &tp_y);
        if ((tp_down != 0u) && (tp_last == 0u))
        {
            if (InRect(tp_x, tp_y, BTN_OFF_X, BTN_Y, BTN_W, BTN_H))
            {
                sys_on = 0u;
            }
            else if (InRect(tp_x, tp_y, BTN_ON_X, BTN_Y, BTN_W, BTN_H))
            {
                sys_on = 1u;
            }
        }
        tp_last = tp_down;

        /* ---------- 蜂鸣器：总开关 + K2 开关共同决定 ---------- */
        BEEP_Set((sys_on != 0u) && (beep_on != 0u));

        /* ---------- 周期刷新常驻温湿度 + 按钮 ---------- */
        if ((g_tick_ms - last_gui_ms) >= GUI_REDRAW_MS)
        {
            last_gui_ms = g_tick_ms;
            DrawScreen();
        }
    }
}
