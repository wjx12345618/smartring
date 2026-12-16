/**
  ******************************************************************************
  * @file    cgq.c
  * @brief   野火指南者 STM32F103VET6  DHT11 温湿度传感器
  *
  *          数据线：PE6（原理图“DHT11/DS18B20接口”，R71 4.7K 上拉到 3V3）
  *          串口  ：USART1，PA9=TX / PA10=RX，115200 8N1，ASCII 输出
  *
  *          主循环每 1.5s 读一次 DHT11：
  *            成功 -> 串口打印 温度(℃) 与 湿度(%RH)
  *            失败 -> 串口打印 DHT11 read error
  ******************************************************************************
  * 接线（外接 DHT11 到板上 DHT11/DS18B20 排针 U16）：
  *            1 脚 VDD -> 3V3
  *            2 脚 DATA -> PE6
  *            4 脚 GND -> GND
  *          （板上默认未焊 DHT11，需外接传感器）
  ******************************************************************************
  */

#include "stm32f10x.h"

/* ------------------------------ 引脚定义 ------------------------------ */
#define DHT11_PORT      GPIOE
#define DHT11_PIN       GPIO_Pin_6

/* ------------------------------ 简单延时 ------------------------------ */
/**
  * @brief  微秒级粗略延时（72MHz，仅用于 DHT11 时序阈值判断）
  */
static void Delay_us(uint32_t us)
{
    volatile uint32_t i;
    while (us--)
    {
        for (i = 0; i < 9; i++)
        {
            ;
        }
    }
}

/**
  * @brief  毫秒级粗略延时
  */
static void Delay_ms(uint32_t ms)
{
    uint32_t i, j;
    for (i = 0; i < ms; i++)
    {
        for (j = 0; j < 7200; j++)
        {
            ;
        }
    }
}

/* ------------------------------ 串口发送 ------------------------------ */
static void USART1_SendByte(uint8_t b)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET)
    {
        ;
    }
    USART_SendData(USART1, b);
}

static void USART1_SendStr(const char *s)
{
    while (*s != '\0')
    {
        USART1_SendByte((uint8_t)*s++);
    }
}

static void USART1_SendNum(uint32_t n)
{
    char buf[8];
    int i = 0;

    if (n == 0u)
    {
        USART1_SendByte('0');
        return;
    }
    while (n != 0u)
    {
        buf[i++] = (char)('0' + n % 10u);
        n /= 10u;
    }
    while (i-- > 0)
    {
        USART1_SendByte(buf[i]);
    }
}

/* ------------------------------ DHT11 引脚方向 ------------------------------ */
static void DHT11_ModeOut(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = DHT11_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &GPIO_InitStructure);
}

static void DHT11_ModeIn(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);

    GPIO_InitStructure.GPIO_Pin  = DHT11_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;   /* 外部 4.7K 上拉 */
    GPIO_Init(DHT11_PORT, &GPIO_InitStructure);
}

/* ------------------------------ DHT11 读一字节 ------------------------------ */
static uint8_t DHT11_ReadByte(void)
{
    uint8_t  data = 0u;
    uint8_t  i;
    uint32_t timeout;

    for (i = 0u; i < 8u; i++)
    {
        data <<= 1;

        /* 等待本 bit 的低电平（约50us）结束，即数据线变高 */
        timeout = 100000u;
        while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 0u)
        {
            if (--timeout == 0u) { break; }
        }

        /* 高电平持续约 26~28us 为 0，约 70us 为 1；延时 30us 后再判断 */
        Delay_us(30u);
        if (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u)
        {
            data |= 1u;
        }

        /* 等待本 bit 高电平结束，进入下一位 */
        timeout = 100000u;
        while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 1u)
        {
            if (--timeout == 0u) { break; }
        }
    }

    return data;
}

/* ------------------------------ DHT11 读一次 ------------------------------ */
/**
  * @param  humi  输出：湿度整数（%RH）
  * @param  temp  输出：温度整数（℃）
  * @retval 1=读取并校验成功，0=失败
  */
static uint8_t DHT11_Read(uint8_t *humi, uint8_t *temp)
{
    uint8_t  buf[5];
    uint8_t  i;
    uint32_t timeout;
    uint16_t sum;

    /* 主机起始信号：拉低总线 >=18ms，再拉高 20~40us */
    DHT11_ModeOut();
    GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
    Delay_ms(18u);
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);
    Delay_us(30u);
    DHT11_ModeIn();

    /* 等待 DHT11 响应：拉低约 80us，再拉高约 80us */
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

    /* 读取 40bit：湿度整数、湿度小数、温度整数、温度小数、校验和 */
    for (i = 0u; i < 5u; i++)
    {
        buf[i] = DHT11_ReadByte();
    }

    /* 校验：前四字节之和的低 8 位应等于校验字节 */
    sum = (uint16_t)buf[0] + buf[1] + buf[2] + buf[3];
    if ((sum & 0xFFu) != buf[4])
    {
        return 0u;
    }

    *humi = buf[0];
    *temp = buf[2];
    return 1u;
}

/* ------------------------------ USART1 初始化 ------------------------------ */
static void USART1_Config(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 |
                           RCC_APB2Periph_GPIOA, ENABLE);

    /* PA9 = TX 复用推挽 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 = RX 浮空输入 */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = 115200u;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits           = USART_StopBits_1;
    USART_InitStructure.USART_Parity             = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode               = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

/* -------------------------------- 主函数 -------------------------------- */
int main(void)
{
    uint8_t humi = 0u;
    uint8_t temp = 0u;

    USART1_Config();
    DHT11_ModeIn();                 /* 释放总线，由上拉电阻拉高 */

    Delay_ms(1000u);                /* DHT11 上电稳定时间 */
    USART1_SendStr("DHT11 ready\r\n");

    while (1)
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

        Delay_ms(1500u);            /* 1.5s 采集一次 */
    }
}

/* --------------------------------- 说明 ---------------------------------
 * 1. 串口助手：115200、8、N、1，ASCII 显示
 * 2. DHT11 接板上 DHT11/DS18B20 排针：VDD=3V3，DATA=PE6，GND
 * 3. 若一直打印 read error：检查接线、上拉、供电，或传感器是否接反
 * 4. DHT11 只输出整数温湿度；小数位固定为 0
 * ------------------------------------------------------------------------ */
