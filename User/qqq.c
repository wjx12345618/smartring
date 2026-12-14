/**
  ******************************************************************************
  * @file    qqq.c
  * @brief   野火指南者 STM32F103VET6 外部中断 + 串口回显（只回最后一个字节）
  *          K1(PA0)  按一下：RGB 七色灯开始循环变色；再按一下：灯灭
  *          K2(PC13) 按一下：蜂鸣器常鸣；再按一下：蜂鸣器停止
  *          USART1   串口发 "123"，只回应最后一个字符 "3"
  ******************************************************************************
  * 硬件连接（依据“野火_指南者原理图_2020-05-06.pdf”）：
  *   K1   -> PA0   按键一端接3V3，R4 4.7K下拉，所以按下为高电平
  *   K2   -> PC13  同上，按下为高电平
  *   RGB  -> PB5(R) / PB0(G) / PB1(B)，共阳极接3V3，低电平点亮
  *   BEEP -> PA8   NPN三极管Q4驱动，PA8输出高电平蜂鸣器响
  *   USART1 -> PA9(TX) / PA10(RX)，板载 CH340G 转 USB，接电脑就是 COM 口
  ******************************************************************************
  * 实现思路：
  *   1. K1、K2 配成上升沿触发的外部中断（EXTI0 / EXTI15_10）
  *   2. 中断里延时20ms消抖，确认仍为高电平再翻转状态
  *   3. 主循环只跑七色灯状态机：灯亮时每500ms换一种颜色
  *   4. 串口中断只保存最新收到的一个字节，后面的覆盖前面的
  *   5. 主循环发现“20ms 内没有新字节”了，才把最后一个字节发回去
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
#define UART_BAUDRATE   115200u         /* 串口波特率，和调试助手保持一致 */
#define ECHO_GAP_MS     20u             /* 判定一串数据结束的空闲时间，单位ms */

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

/* 串口回显：只用两个变量，后到的字节直接覆盖先到的 */
static volatile uint8_t g_rx_char = 0u; /* 最新收到的一个字节 */
static volatile uint8_t g_rx_new  = 0u; /* 1 = 有新字节待回显 */

/* ------------------------------ 延时函数 ------------------------------ */
/**
  * @brief  粗略毫秒延时（72MHz 主频）
  * @param  ms 延时长度，单位ms
  * @note   用于中断消抖和主循环计时，不依赖 SysTick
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

/* ------------------------------ 串口发送 ------------------------------ */
/**
  * @brief  串口发一个字节（查询方式，等 TXE 置位）
  * @param  ch 要发送的字节
  */
static void USART1_SendByte(uint8_t ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
    {
    }
    USART_SendData(USART1, (uint16_t)ch);
}

/**
  * @brief  串口发一个字符串
  * @param  str 以 0 结尾的字符串
  */
static void USART1_SendString(const char *str)
{
    while (*str != '\0')
    {
        USART1_SendByte((uint8_t)(*str));
        str++;
    }

    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET)
    {
    }
}

/* ------------------------------ 串口初始化 ------------------------------ */
/**
  * @brief  USART1 初始化：115200 / 8位 / 无校验 / 1位停止位，开接收中断
  * @note   PA9 = TX（复用推挽），PA10 = RX（浮空输入）
  */
static void USART1_Config(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* PA9 复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 浮空输入 */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = UART_BAUDRATE;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    /* 打开接收非空中断 */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0u;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0u;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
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
                USART1_SendString("[K1] RGB lamp ON\r\n");
            }
            else
            {
                g_lamp_on = 0u;
                USART1_SendString("[K1] RGB lamp OFF\r\n");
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
                USART1_SendString("[K2] BEEP ON\r\n");
            }
            else
            {
                g_beep_on = 0u;
                BEEP_Set(0u);
                USART1_SendString("[K2] BEEP OFF\r\n");
            }
        }

        EXTI_ClearITPendingBit(KEY2_EXTI_LINE);
    }
}

/**
  * @brief  USART1 中断：只保存最新一个字节
  * @note   后面的字节直接覆盖前面的，所以发 "123" 最终只留下 "3"
  */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        g_rx_char = (uint8_t)USART_ReceiveData(USART1);
        g_rx_new  = 1u;
    }
    else if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);    /* 溢出：读 DR 清标志 */
    }
}

/* ------------------------------ 串口回显 ------------------------------ */
/**
  * @brief  回显任务：只回一串数据里的最后一个字节
  * @note   收到字节后等 ECHO_GAP_MS 毫秒，期间没有新字节才发送；
  *         所以连续发 "123" 只会回应 "3"，前面的 1、2 直接丢掉
  */
static void Echo_Task(void)
{
    uint16_t idle;

    if (g_rx_new == 0u)
    {
        return;
    }

    g_rx_new = 0u;                          /* 先清标志，再看后面还有没有新字节 */

    for (idle = 0u; idle < ECHO_GAP_MS; idle++)
    {
        Delay_ms(1u);

        if (g_rx_new != 0u)
        {
            g_rx_new = 0u;                  /* 又来新字节，重新开始计时 */
            idle     = 0u;
        }
    }

    USART1_SendByte(g_rx_char);             /* 只发最后一个字节 */
}

/* -------------------------------- 主函数 -------------------------------- */
int main(void)
{
    uint16_t i;
    uint8_t  lamp_shown = 0u;

    GPIO_Config();
    EXTI_Config();
    USART1_Config();

    RGB_Show(0u);           /* 上电：灯灭 */
    BEEP_Set(0u);           /* 上电：蜂鸣器不响 */

    USART1_SendString("\r\n[STM32F103] echo last byte only, 115200 8-N-1\r\n");

    while (1)
    {
        Echo_Task();            /* 串口：只回最后一个字节 */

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
 * 1. 串口发 "123"：先到的 1、2 被后面的字节覆盖，20ms 内没有新数据后只回 "3"
 * 2. 想改判定时间：修改 ECHO_GAP_MS，数值越大越迟钝（逐字敲也会合并成一个）
 * 3. 按键为高电平有效（4.7K 下拉 + 按键接 3V3），EXTI 必须用上升沿
 * 4. 蜂鸣器为 NPN 驱动，PA8 高电平响，别照抄 PNP 低电平响的代码
 * 5. 调试助手：COM 口 + 115200 + 8 + N + 1，ASCII 显示，不要勾 HEX 发送
 * ------------------------------------------------------------------------ */
