/**
  ******************************************************************************
  * @file    qqq.c
  * @brief   野火指南者 STM32F103VET6 外部中断作业
  *          K1(PA0)  按一下：RGB 七色灯开始循环变色；再按一下：灯灭
  *          K2(PC13) 按一下：蜂鸣器常鸣；再按一下：蜂鸣器停止
  ******************************************************************************
  * 硬件连接（依据“野火_指南者原理图_2020-05-06.pdf”）：
  *   K1   -> PA0   按键一端接3V3，R4 4.7K下拉，所以按下为高电平
  *   K2   -> PC13  同上，按下为高电平
  *   RGB  -> PB5(R) / PB0(G) / PB1(B)，共阳极接3V3，低电平点亮
  *   BEEP -> PA8   NPN三极管Q4驱动，PA8输出高电平蜂鸣器响
  ******************************************************************************
  * 实现思路：
  *   1. K1、K2 配置为上升沿触发的外部中断（EXTI0 / EXTI15_10）
  *   2. 中断服务函数里延时20ms消抖，确认仍为高电平后翻转对应状态
  *   3. 主循环只负责七色灯的状态机：灯亮时每500ms换一种颜色
  *   4. 蜂鸣器在中断里直接置位/复位PA8，主循环不参与
  ******************************************************************************
  */

#include "stm32f10x.h"

/* ------------------------------ 引脚定义 ------------------------------ */
#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5      /* 红 */
#define RGB_G_PIN       GPIO_Pin_0      /* 绿 */
#define RGB_B_PIN       GPIO_Pin_1      /* 蓝 */
#define RGB_ALL_PIN     (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

#define KEY1_PORT       GPIOA
#define KEY1_PIN        GPIO_Pin_0      /* K1 */
#define KEY1_EXTI_LINE  EXTI_Line0
#define KEY1_IRQn       EXTI0_IRQn

#define KEY2_PORT       GPIOC
#define KEY2_PIN        GPIO_Pin_13     /* K2 */
#define KEY2_EXTI_LINE  EXTI_Line13
#define KEY2_IRQn       EXTI15_10_IRQn

#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8      /* 蜂鸣器 */

/* ------------------------------ 参数定义 ------------------------------ */
#define COLOR_PERIOD_MS 500u            /* 每种颜色保持的时间，单位ms */
#define DEBOUNCE_MS     20u             /* 按键消抖时间，单位ms */
#define COLOR_NUM       7u              /* 七种颜色 */

/* ------------------------------ 颜色定义 ------------------------------ */
#define CLR_R           0x01u           /* 位为1表示该通道点亮 */
#define CLR_G           0x02u
#define CLR_B           0x04u

/* 红、绿、蓝、黄、青、紫、白 */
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

/* --------------------------- 中断与主循环共用变量 --------------------------- */
volatile uint8_t g_lamp_on     = 0u;    /* 0 = 灯灭，1 = 七色循环 */
volatile uint8_t g_beep_on     = 0u;    /* 0 = 蜂鸣器停，1 = 常鸣 */
volatile uint8_t g_color_index = 0u;    /* 当前颜色序号 0 ~ 6 */

/* ------------------------------ 延时函数 ------------------------------ */
/**
  * @brief  粗略毫秒延时（72MHz 主频）
  * @param  ms 延时长度，单位ms
  * @note   用于中断消抖和主循环换色计时，不依赖 SysTick
  */
void Delay_ms(uint32_t ms)
{
    uint32_t i, j;

    for (i = 0u; i < ms; i++)
    {
        for (j = 0u; j < 7200u; j++)
        {
        }
    }
}

/* ------------------------------ RGB 显示 ------------------------------ */
/**
  * @brief  按颜色位掩码点亮 RGB 灯
  * @param  color 颜色位掩码，0 表示三路全灭
  * @note   共阳极接3V3，引脚输出低电平对应的颜色才亮
  */
static void RGB_Show(uint8_t color)
{
    uint16_t set_mask = 0u;     /* 需要输出高电平（熄灭）的引脚 */
    uint16_t clr_mask = 0u;     /* 需要输出低电平（点亮）的引脚 */

    if ((color & CLR_R) != 0u) { clr_mask |= RGB_R_PIN; } else { set_mask |= RGB_R_PIN; }
    if ((color & CLR_G) != 0u) { clr_mask |= RGB_G_PIN; } else { set_mask |= RGB_G_PIN; }
    if ((color & CLR_B) != 0u) { clr_mask |= RGB_B_PIN; } else { set_mask |= RGB_B_PIN; }

    GPIO_SetBits(RGB_PORT, set_mask);
    GPIO_ResetBits(RGB_PORT, clr_mask);
}

/* ------------------------------ 蜂鸣器控制 ------------------------------ */
/**
  * @brief  蜂鸣器开关
  * @param  on 1 = 鸣叫，0 = 停止
  * @note   PA8 高电平 -> NPN 三极管导通 -> 蜂鸣器响
  */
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

/* ------------------------------ GPIO 初始化 ------------------------------ */
/**
  * @brief  初始化 RGB、蜂鸣器和两个按键的 GPIO
  */
static void GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* GPIOA / GPIOB / GPIOC / AFIO 时钟（都在 APB2 上） */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* RGB 三路：推挽输出，先输出高电平（共阳，灯灭） */
    GPIO_InitStructure.GPIO_Pin   = RGB_ALL_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
    GPIO_SetBits(RGB_PORT, RGB_ALL_PIN);

    /* 蜂鸣器：推挽输出，先输出低电平（NPN，不响） */
    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);

    /* K1 / K2：下拉输入（外部已有 4.7K 下拉，平时为低电平） */
    GPIO_InitStructure.GPIO_Pin  = KEY1_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);
}

/* ------------------------------ EXTI 初始化 ------------------------------ */
/**
  * @brief  配置 K1、K2 为上升沿触发的外部中断，并设置 NVIC
  */
static void EXTI_Config(void)
{
    EXTI_InitTypeDef   EXTI_InitStructure;
    NVIC_InitTypeDef   NVIC_InitStructure;

    /* 把 EXTI0 映射到 PA0，把 EXTI13 映射到 PC13 */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);

    /* 两个按键都是“按下接3V3”，所以选择上升沿触发 */
    EXTI_InitStructure.EXTI_Line    = KEY1_EXTI_LINE | KEY2_EXTI_LINE;
    EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    /* 中断优先级分组：2 位抢占优先级 + 2 位响应优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    NVIC_InitStructure.NVIC_IRQChannel                   = KEY1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1u;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0u;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel                   = KEY2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2u;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0u;
    NVIC_Init(&NVIC_InitStructure);
}

/* ------------------------------ 中断服务函数 ------------------------------ */
/**
  * @brief  K1 外部中断：翻转七色灯开关
  * @note   PA0 上升沿进入，延时20ms后仍为高电平才认为是有效按下
  */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY1_EXTI_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(KEY1_EXTI_LINE);

        Delay_ms(DEBOUNCE_MS);

        if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == Bit_SET)
        {
            if (g_lamp_on == 0u)
            {
                g_color_index = 0u;     /* 每次点亮都从红色开始 */
                g_lamp_on     = 1u;
            }
            else
            {
                g_lamp_on = 0u;
            }
        }

        /* 消抖期间产生的抖动边沿一并清掉，防止一次按键触发两次 */
        EXTI_ClearITPendingBit(KEY1_EXTI_LINE);
    }
}

/**
  * @brief  K2 外部中断：翻转蜂鸣器开关
  * @note   PC13 上升沿进入，延时20ms后仍为高电平才认为是有效按下
  */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY2_EXTI_LINE) != RESET)
    {
        EXTI_ClearITPendingBit(KEY2_EXTI_LINE);

        Delay_ms(DEBOUNCE_MS);

        if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == Bit_SET)
        {
            if (g_beep_on == 0u)
            {
                g_beep_on = 1u;
                BEEP_Set(1u);
            }
            else
            {
                g_beep_on = 0u;
                BEEP_Set(0u);
            }
        }

        EXTI_ClearITPendingBit(KEY2_EXTI_LINE);
    }
}

/* -------------------------------- 主函数 -------------------------------- */
int main(void)
{
    uint16_t i;
    uint8_t  lamp_shown = 0u;

    GPIO_Config();
    EXTI_Config();

    RGB_Show(0u);           /* 上电：灯灭 */
    BEEP_Set(0u);           /* 上电：蜂鸣器不响 */

    while (1)
    {
        /* 灯灭时什么也不做，等待 K1 中断把 g_lamp_on 置 1 */
        if (g_lamp_on == 0u)
        {
            if (lamp_shown != 0u)
            {
                RGB_Show(0u);
                lamp_shown = 0u;
            }
            continue;
        }

        /* 灯亮：显示当前颜色 */
        lamp_shown = 1u;
        RGB_Show(ColorTable[g_color_index]);

        /* 保持 COLOR_PERIOD_MS，期间每 1ms 检查一次是否被 K1 关掉 */
        for (i = 0u; i < COLOR_PERIOD_MS; i++)
        {
            Delay_ms(1u);
            if (g_lamp_on == 0u)
            {
                break;
            }
        }

        if (g_lamp_on != 0u)
        {
            g_color_index++;
            if (g_color_index >= COLOR_NUM)
            {
                g_color_index = 0u;     /* 七色循环 */
            }
        }
        else
        {
            RGB_Show(0u);               /* 关灯立即生效 */
            lamp_shown = 0u;
        }
    }
}

/* --------------------------------- 说明 ---------------------------------
 * 1. 改换色速度：修改 COLOR_PERIOD_MS，数值越小闪得越快
 * 2. 改颜色顺序：调整 ColorTable 中 7 个元素的排列即可
 * 3. 按键为“高电平有效”（原理图：4.7K 下拉 + 按键接 3V3），
 *    所以 EXTI 触发方式必须是 EXTI_Trigger_Rising，不能写成下降沿
 * 4. 蜂鸣器为 NPN 驱动（PA8 高电平响），不要照抄网上 PNP 低电平响的代码
 * 5. 若要把蜂鸣器改成“滴-滴”断续声，可在主循环里用软件定时翻转 PA8
 * ------------------------------------------------------------------------ */
