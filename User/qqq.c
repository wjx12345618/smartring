/**
  ******************************************************************************
  * @file    qqq.c
  * @brief   野火指南者 STM32F103VET6
  *          SysTick 精准 500ms 定时 + 串口字符命令控制
  *
  *          串口助手发送字符（char）：
  *            '1' -> RGB 灯开启，并按 500ms 节拍七色循环
  *            '2' -> RGB 灯熄灭
  *            '3' -> 蜂鸣器常鸣
  *            '4' -> 蜂鸣器停止
  *            其他字符 -> 灯和蜂鸣器都保持原状态，不做任何反应
  ******************************************************************************
  * 硬件连接（依据“野火_指南者原理图_2020-05-06.pdf”）：
  *   RGB  -> PB5(R) / PB0(G) / PB1(B)，共阳极接3V3，低电平点亮
  *   BEEP -> PA8，NPN 三极管驱动，输出高电平蜂鸣器响
  *   USART1 -> PA9(TX) / PA10(RX)，板载 CH340G，波特率 115200
  ******************************************************************************
  */

#include "stm32f10x.h"

/* ------------------------------ 引脚定义 ------------------------------ */
#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5
#define RGB_G_PIN       GPIO_Pin_0
#define RGB_B_PIN       GPIO_Pin_1
#define RGB_ALL_PIN     (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8

/* ------------------------------ 参数定义 ------------------------------ */
#define COLOR_PERIOD_MS 500u            /* SysTick 调度的换色周期：500ms */
#define COLOR_NUM       7u
#define UART_BAUDRATE   115200u

/* ------------------------------ 颜色定义 ------------------------------ */
#define CLR_R           0x01u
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

/* ------------------------------ 全局变量 ------------------------------ */
static volatile uint32_t g_tick_ms = 0u;   /* SysTick 每 1ms 加 1 */

/* 串口收到的字符：中断写入，主循环读取解析 */
static volatile char    g_rx_char = 0;
static volatile uint8_t g_rx_flag = 0u;    /* 1 = 收到一个新字符 */

/* ------------------------------ SysTick ------------------------------ */
/**
  * @brief  SysTick 中断服务函数：1ms 进入一次
  */
void SysTick_Handler(void)
{
    g_tick_ms++;
}

/**
  * @brief  获取系统运行毫秒数（32位无符号，差值判断不受回绕影响）
  */
static uint32_t millis(void)
{
    return g_tick_ms;
}

/* ------------------------------ RGB 显示 ------------------------------ */
/**
  * @brief  按颜色位掩码点亮 RGB 灯，0 表示全灭
  * @note   共阳极，低电平点亮
  */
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

/* ------------------------------ 蜂鸣器 ------------------------------ */
/**
  * @brief  on=1 蜂鸣器响（PA8 高电平），on=0 停止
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
static void GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB, ENABLE);

    /* RGB 推挽输出，初始高电平 = 灭 */
    GPIO_InitStructure.GPIO_Pin   = RGB_ALL_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
    GPIO_SetBits(RGB_PORT, RGB_ALL_PIN);

    /* 蜂鸣器推挽输出，初始低电平 = 不响 */
    GPIO_InitStructure.GPIO_Pin   = BEEP_PIN;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
}

/* ------------------------------ USART1 初始化 ------------------------------ */
/**
  * @brief  115200 / 8 / N / 1，开启接收中断；PA9=TX，PA10=RX
  */
static void USART1_Config(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 |
                           RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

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

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1u;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0u;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

/* ------------------------------ 串口接收中断 ------------------------------ */
/**
  * @brief  每收到一个字符进入一次，只做存储，命令解析放在主循环
  */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        g_rx_char = (char)USART_ReceiveData(USART1);
        g_rx_flag = 1u;
    }
    else if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);    /* 溢出时读 DR 清除 ORE */
    }
}

/* -------------------------------- 主函数 -------------------------------- */
int main(void)
{
    uint8_t  lamp_on = 0u;       /* 灯是否处于开启（七色循环）状态 */
    uint8_t  color   = 0u;       /* 当前颜色序号 */
    uint32_t last_ms = 0u;       /* 上一次换色的时间戳 */
    char     cmd;

    GPIO_Config();
    USART1_Config();

    /* SysTick：72MHz / 1000 = 72000 个时钟，精准 1ms 中断 */
    SysTick_Config(SystemCoreClock / 1000u);

    RGB_Show(0u);
    BEEP_Set(0u);

    while (1)
    {
        /* ---------------- 串口命令解析（char 型） ---------------- */
        if (g_rx_flag != 0u)
        {
            g_rx_flag = 0u;
            cmd = g_rx_char;

            switch (cmd)
            {
                case '1':                       /* 开灯：立即显示第一种颜色 */
                    lamp_on = 1u;
                    color   = 0u;
                    last_ms = millis();
                    RGB_Show(ColorTable[color]);
                    break;

                case '2':                       /* 关灯并停止换色 */
                    lamp_on = 0u;
                    RGB_Show(0u);
                    break;

                case '3':                       /* 蜂鸣器响 */
                    BEEP_Set(1u);
                    break;

                case '4':                       /* 蜂鸣器停 */
                    BEEP_Set(0u);
                    break;

                default:                        /* 其他字符：什么都不改变 */
                    break;
            }
        }

        /* ---------------- SysTick 调度：每 500ms 换一种颜色 ---------------- */
        if (lamp_on != 0u)
        {
            if ((millis() - last_ms) >= COLOR_PERIOD_MS)
            {
                last_ms += COLOR_PERIOD_MS;    /* 固定节拍，不累积误差 */

                color++;
                if (color >= COLOR_NUM)
                {
                    color = 0u;
                }
                RGB_Show(ColorTable[color]);
            }
        }
    }
}

/* --------------------------------- 说明 ---------------------------------
 * 1. 串口助手：115200、8、N、1，ASCII 发送，不要勾 HEX，不需要回车
 * 2. 发 1 灯开始按 500ms 七色循环；发 2 灯灭；发 3 蜂鸣器响；发 4 停
 * 3. 发 0、5~9、字母等任何其他内容，灯和蜂鸣器都保持原样
 * 4. 若要求发 1 后只是固定颜色常亮、不换色：删除主循环最后的 500ms 换色 if 块
 * 5. 若要求发 1 后灯以 500ms 亮灭闪烁：把换色块改成在 ColorTable[0] 与 0 间切换
 * ------------------------------------------------------------------------ */
