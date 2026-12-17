/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火指南者 STM32F103VET6 + FreeRTOS 9.0.0 多任务示例
  *
  *          任务划分：
  *            LedTask   : RGB 灯，500ms 七色循环，受开关状态控制
  *            BeepTask  : 蜂鸣器状态输出
  *            CmdTask   : 解析串口字符 1开灯 / 2关灯 / 3蜂鸣器响 / 4停，其他忽略
  *            Dht11Task : 周期读取 PE6 上的 DHT11，串口打印温湿度
  *
  *          中断：
  *            K1(PA0) 外部中断 -> 翻转灯开关
  *            K2(PC13) 外部中断 -> 翻转蜂鸣器开关
  *            USART1 接收中断   -> 保存命令字符
  *
  *          硬件：RGB PB5/PB0/PB1 共阳极低电平点亮；BEEP PA8 高电平响；
  *                DHT11 DATA=PE6；USART1 PA9/PA10 115200 8N1
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"

/* ------------------------------ 引脚定义 ------------------------------ */
#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PIN       GPIO_Pin_1
#define RGB_ALL_PIN     (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8

#define KEY1_PORT       GPIOA
#define KEY1_PIN        GPIO_Pin_0
#define KEY2_PORT       GPIOC
#define KEY2_PIN        GPIO_Pin_13

#define DHT11_PORT      GPIOE
#define DHT11_PIN       GPIO_Pin_6

/* ------------------------------ 颜色表 ------------------------------ */
#define CLR_R   0x01u
#define CLR_G   0x02u
#define CLR_B   0x04u
#define COLOR_NUM 7u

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

/* ------------------------------ 全局状态 ------------------------------ */
static volatile uint8_t s_lamp_on  = 0u;
static volatile uint8_t s_beep_on  = 0u;
static volatile uint8_t s_lamp_clr = 0u;

static volatile char    s_rx_char  = 0;
static volatile uint8_t s_rx_flag  = 0u;

/* ============================ 底层硬件驱动 ============================ */

static void RGB_Show(uint8_t color)
{
    uint16_t set_mask = 0u;
    uint16_t clr_mask = 0u;

    if ((color & CLR_R) != 0u) { clr_mask |= RGB_R_PIN; } else { set_mask |= RGB_R_PIN; }
    if ((color & CLR_G) != 0u) { clr_mask |= RGB_G_PIN; } else { set_mask |= RGB_G_PIN; }
    if ((color & CLR_B) != 0u) { clr_mask |= RGB_B_PIN; } else { set_mask |= RGB_B_PIN; }

    GPIO_SetBits(RGB_PORT, set_mask);
    GPIO_ResetBits(RGB_PORT, clr_mask);
}

static void BEEP_Set(uint8_t on)
{
    if (on != 0u) { GPIO_SetBits(BEEP_PORT, BEEP_PIN); }
    else          { GPIO_ResetBits(BEEP_PORT, BEEP_PIN); }
}

/* ------------------------------ 串口发送 ------------------------------ */
static void USART1_SendByte(uint8_t b)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) { ; }
    USART_SendData(USART1, b);
}

static void USART1_SendStr(const char *s)
{
    while (*s != '\0') { USART1_SendByte((uint8_t)*s++); }
}

static void USART1_SendNum(uint32_t n)
{
    char buf[8];
    int i = 0;
    if (n == 0u) { USART1_SendByte('0'); return; }
    while (n != 0u) { buf[i++] = (char)('0' + n % 10u); n /= 10u; }
    while (i-- > 0) { USART1_SendByte(buf[i]); }
}

/* ------------------------------ 简单延时 ------------------------------ */
static void Delay_us(uint32_t us)
{
    volatile uint32_t i;
    while (us--) { for (i = 0; i < 9; i++) { ; } }
}

static void Delay_ms(uint32_t ms)
{
    uint32_t i, j;
    for (i = 0; i < ms; i++) { for (j = 0; j < 7200; j++) { ; } }
}

/* ------------------------------ DHT11 驱动 ------------------------------ */
static void DHT11_ModeOut(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
    g.GPIO_Pin   = DHT11_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &g);
}

static void DHT11_ModeIn(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
    g.GPIO_Pin  = DHT11_PIN;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(DHT11_PORT, &g);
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
        if (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u) { data |= 1u; }
        timeout = 100000u;
        while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u)
        {
            if (--timeout == 0u) { break; }
        }
    }
    return data;
}

static uint8_t DHT11_Read(uint8_t *humi, uint8_t *temp)
{
    uint8_t  buf[5];
    uint8_t  i;
    uint16_t sum;
    uint32_t timeout;

    DHT11_ModeOut();
    GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
    Delay_ms(18u);
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);
    Delay_us(30u);
    DHT11_ModeIn();

    timeout = 100000u;
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u) { if (--timeout == 0u) { return 0u; } }
    timeout = 100000u;
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 0u) { if (--timeout == 0u) { return 0u; } }
    timeout = 100000u;
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u) { if (--timeout == 0u) { return 0u; } }

    for (i = 0u; i < 5u; i++) { buf[i] = DHT11_ReadByte(); }

    sum = (uint16_t)buf[0] + buf[1] + buf[2] + buf[3];
    if ((sum & 0xFFu) != buf[4]) { return 0u; }

    *humi = buf[0];
    *temp = buf[2];
    return 1u;
}

/* ============================ 外设初始化 ============================ */
static void Board_GPIO_Init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOE, ENABLE);

    /* RGB 推挽输出，初始高电平 = 灭 */
    g.GPIO_Pin    = RGB_ALL_PIN;
    g.GPIO_Mode   = GPIO_Mode_Out_PP;
    g.GPIO_Speed  = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &g);
    GPIO_SetBits(RGB_PORT, RGB_ALL_PIN);

    /* 蜂鸣器推挽输出，初始低电平 = 停 */
    g.GPIO_Pin = BEEP_PIN;
    GPIO_Init(BEEP_PORT, &g);
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);

    /* K1=PA0、K2=PC13，下拉输入，按下为高电平 */
    g.GPIO_Pin  = KEY1_PIN;
    g.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(KEY1_PORT, &g);
    g.GPIO_Pin  = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &g);
}

static void Key_EXTI_Init(void)
{
    NVIC_InitTypeDef n;
    EXTI_InitTypeDef e;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    e.EXTI_Line    = EXTI_Line0;
    e.EXTI_Mode    = EXTI_Mode_Interrupt;
    e.EXTI_Trigger = EXTI_Trigger_Rising;
    e.EXTI_LineCmd = ENABLE;
    EXTI_Init(&e);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource13);
    e.EXTI_Line    = EXTI_Line13;
    e.EXTI_Mode    = EXTI_Mode_Interrupt;
    e.EXTI_Trigger = EXTI_Trigger_Rising;
    e.EXTI_LineCmd = ENABLE;
    EXTI_Init(&e);

    n.NVIC_IRQChannel                   = EXTI0_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 5u;
    n.NVIC_IRQChannelSubPriority        = 0u;
    n.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&n);

    n.NVIC_IRQChannel                   = EXTI15_10_IRQn;
    NVIC_Init(&n);
}

static void USART1_Init(void)
{
    GPIO_InitTypeDef  g;
    USART_InitTypeDef u;
    NVIC_InitTypeDef  n;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    g.GPIO_Pin   = GPIO_Pin_9;
    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &g);

    g.GPIO_Pin  = GPIO_Pin_10;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &g);

    u.USART_BaudRate             = 115200u;
    u.USART_WordLength           = USART_WordLength_8b;
    u.USART_StopBits             = USART_StopBits_1;
    u.USART_Parity               = USART_Parity_No;
    u.USART_HardwareFlowControl  = USART_HardwareFlowControl_None;
    u.USART_Mode                 = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &u);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    n.NVIC_IRQChannel                   = USART1_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 5u;
    n.NVIC_IRQChannelSubPriority        = 0u;
    n.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&n);

    USART_Cmd(USART1, ENABLE);
}

/* ============================ 中断服务函数 ============================ */
/* K1：切换灯开关 */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        s_lamp_on = (s_lamp_on == 0u) ? 1u : 0u;
        EXTI_ClearITPendingBit(EXTI_Line0);
    }
}

/* K2：切换蜂鸣器开关 */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line13) != RESET)
    {
        s_beep_on = (s_beep_on == 0u) ? 1u : 0u;
        EXTI_ClearITPendingBit(EXTI_Line13);
    }
}

/* 串口接收：只保存最新字符 */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        s_rx_char = (char)USART_ReceiveData(USART1);
        s_rx_flag = 1u;
    }
    else if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);
    }
}

/* ============================ FreeRTOS 任务 ============================ */

/* LED 任务：500ms 换色循环 */
static void vLedTask(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        if (s_lamp_on != 0u)
        {
            s_lamp_clr++;
            if (s_lamp_clr >= COLOR_NUM) { s_lamp_clr = 0u; }
            RGB_Show(ColorTable[s_lamp_clr]);
        }
        else
        {
            RGB_Show(0u);
        }
        vTaskDelay(pdMS_TO_TICKS(500u));
    }
}

/* 蜂鸣器任务：跟踪开关状态 */
static void vBeepTask(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        BEEP_Set(s_beep_on);
        vTaskDelay(pdMS_TO_TICKS(100u));
    }
}

/* 串口命令任务 */
static void vCmdTask(void *pvParameters)
{
    char c;
    (void)pvParameters;
    for (;;)
    {
        if (s_rx_flag != 0u)
        {
            s_rx_flag = 0u;
            c = s_rx_char;
            switch (c)
            {
                case '1': s_lamp_on = 1u; break;
                case '2': s_lamp_on = 0u; break;
                case '3': s_beep_on = 1u; break;
                case '4': s_beep_on = 0u; break;
                default: break;     /* 其他字符不动作 */
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20u));
    }
}

/* DHT11 采集任务 */
static void vDht11Task(void *pvParameters)
{
    uint8_t humi = 0u;
    uint8_t temp = 0u;
    (void)pvParameters;

    vTaskDelay(pdMS_TO_TICKS(1000u));
    for (;;)
    {
        if (DHT11_Read(&humi, &temp) != 0u)
        {
            USART1_SendStr("Temp: ");
            USART1_SendNum(temp);
            USART1_SendStr(" C  Humi: ");
            USART1_SendNum(humi);
            USART1_SendStr(" %RH\r\n");
        }
        else
        {
            USART1_SendStr("DHT11 read error\r\n");
        }
        vTaskDelay(pdMS_TO_TICKS(1500u));
    }
}

/* -------------------------------- 主函数 -------------------------------- */
int main(void)
{
    /* FreeRTOS on Cortex-M3 必须：4 位抢占优先级分组，向量表定位到 Flash 起始 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
    NVIC_SetVectorTable(NVIC_VectTab_FLASH, 0x0);

    Board_GPIO_Init();
    Key_EXTI_Init();
    USART1_Init();

    /* 开机探针：能收到这行说明 main 已执行到此处、串口 TX 正常 */
    USART1_SendStr("FreeRTOS start\r\n");

    xTaskCreate(vLedTask,   "LED",  128, NULL, 2u, NULL);
    xTaskCreate(vBeepTask,  "BEEP", 128, NULL, 2u, NULL);
    xTaskCreate(vCmdTask,   "CMD",  128, NULL, 2u, NULL);
    xTaskCreate(vDht11Task, "DHT",  256, NULL, 1u, NULL);

    vTaskStartScheduler();

    for (;;) { ; }
}
