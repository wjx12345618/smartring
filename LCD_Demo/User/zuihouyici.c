/**
  ******************************************************************************
  * @file    zuihouyici.c
  * @brief   野火指南者 STM32F103VET6  emWin 综合演示（裸机主循环）
  *
  *          保留原有功能：
  *            串口命令  '1' RGB 开灯 500ms 七色循环
  *                      '2' RGB 关灯
  *                      '3' 蜂鸣器响
  *                      '4' 蜂鸣器停
  *                      其他字符 灯与蜂鸣器均不响应
  *            K1(PA0) 外部中断：切换 LCD 背景颜色
  *            K2(PC13) 外部中断：翻转蜂鸣器
  *            DHT11(PE6) 周期采集温湿度
  *            MPU6050(I2C1: PB6=SCL PB7=SDA) 周期采集加速度/陀螺仪
  *            触摸屏 XPT2046 按下边沿切换背景色
  *
  *          emWin 显示：标题、温度、湿度、三轴加速度、三轴陀螺仪、触摸坐标
  *
  *          硬件引脚（依原理图 2020-05-06）：
  *            RGB  -> PB5(R) / PB0(G) / PB1(B)  共阳，低电平点亮
  *            BEEP -> PA8  NPN 高电平导通响
  *            USART1 -> PA9(TX) / PA10(RX) 115200 8N1
  *            DHT11 -> PE6  外部 4.7K 上拉到 3V3
  *            MPU6050 -> SCL=PB6 SDA=PB7 AD0 接地 地址 0x68
  *            K1 -> PA0(下拉,按下高电平)  K2 -> PC13(下拉,按下高电平)
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "GUI.h"
#include "xpt2046.h"
#include "mpu6050.h"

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
#define UART_BAUDRATE   115200u
#define DHT_PERIOD_MS   1500u
#define MPU_PERIOD_MS   200u
#define GUI_REDRAW_MS   200u

#define CLR_R           0x01u
#define CLR_G           0x02u
#define CLR_B           0x04u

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

/* K1 切换的 LCD 背景色（RGB8888，emWin 自动转 RGB565） */
static const GUI_COLOR BgColorTable[] =
{
    0x00000000u,   /* 黑   */
    0x00102040u,   /* 深蓝 */
    0x00003020u,   /* 深绿 */
    0x00301030u    /* 深紫 */
};
#define BG_NUM  (sizeof(BgColorTable) / sizeof(BgColorTable[0]))

/* ------------------------------ 全局变量 ----------------------------- */
static volatile uint32_t g_tick_ms = 0u;

static volatile char     g_rx_char = 0;
static volatile uint8_t   g_rx_flag = 0u;

static volatile uint8_t   k1_flag   = 0u;

static uint8_t  g_temp = 0u;
static uint8_t  g_humi = 0u;

static MPU6050_Data g_mpu;          /* 六轴数据 */

static uint8_t  lamp_on = 0u;
static uint8_t  color   = 0u;
static uint32_t last_color_ms = 0u;

static uint8_t  beep_on = 0u;
static uint8_t  bg_idx  = 0u;

static uint16_t g_tp_x = 0u;
static uint16_t g_tp_y = 0u;
static uint8_t  g_tp_down = 0u;
static uint8_t  g_tp_last = 0u;

/* ------------------------------ 延时 --------------------------------- */
static void Delay_us(uint32_t us)
{
    volatile uint32_t i;
    while (us--)
    {
        for (i = 0u; i < 9u; i++) { ; }
    }
}

/* ------------------------------ SysTick ----------------------------- */
void SysTick_Handler(void)
{
    g_tick_ms++;
}

static uint32_t millis(void)
{
    return g_tick_ms;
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

    /* RGB 推挽输出，默认高电平 = 灭 */
    gi.GPIO_Pin   = RGB_ALL_PIN;
    gi.GPIO_Mode  = GPIO_Mode_Out_PP;
    gi.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &gi);
    GPIO_SetBits(RGB_PORT, RGB_ALL_PIN);

    /* 蜂鸣器推挽输出，默认低电平 = 停 */
    gi.GPIO_Pin = BEEP_PIN;
    GPIO_Init(BEEP_PORT, &gi);
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
}

/* ------------------------------ USART1 ----------------------------- */
static void USART1_Config(void)
{
    GPIO_InitTypeDef  gi;
    USART_InitTypeDef ui;
    NVIC_InitTypeDef  nvi;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 |
                           RCC_APB2Periph_GPIOA, ENABLE);

    gi.GPIO_Pin   = GPIO_Pin_9;
    gi.GPIO_Mode  = GPIO_Mode_AF_PP;
    gi.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gi);

    gi.GPIO_Pin  = GPIO_Pin_10;
    gi.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gi);

    ui.USART_BaudRate            = UART_BAUDRATE;
    ui.USART_WordLength          = USART_WordLength_8b;
    ui.USART_StopBits            = USART_StopBits_1;
    ui.USART_Parity              = USART_Parity_No;
    ui.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    ui.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &ui);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    nvi.NVIC_IRQChannel                   = USART1_IRQn;
    nvi.NVIC_IRQChannelPreemptionPriority = 1u;
    nvi.NVIC_IRQChannelSubPriority        = 0u;
    nvi.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvi);

    USART_Cmd(USART1, ENABLE);
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        g_rx_char = (char)USART_ReceiveData(USART1);
        g_rx_flag = 1u;
    }
    else if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);
    }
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

    /* K1 PA0 下拉输入 */
    gi.GPIO_Pin  = GPIO_Pin_0;
    gi.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(GPIOA, &gi);

    /* K2 PC13 下拉输入 */
    gi.GPIO_Pin = GPIO_Pin_13;
    GPIO_Init(GPIOC, &gi);

    /* K1 -> EXTI0 上升沿 */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);
    ei.EXTI_Line    = EXTI_Line0;
    ei.EXTI_Mode    = EXTI_Mode_Interrupt;
    ei.EXTI_Trigger = EXTI_Trigger_Rising;
    ei.EXTI_LineCmd = ENABLE;
    EXTI_Init(&ei);

    /* K2 -> EXTI13 上升沿（共享 EXTI15_10 通道） */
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

/* K1：只置标志，主循环里切换背景色（中断内不调用 GUI） */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        k1_flag = 1u;
        EXTI_ClearITPendingBit(EXTI_Line0);
    }
}

/* K2：翻转蜂鸣器 */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line13) != RESET)
    {
        beep_on = (uint8_t)(!beep_on);
        BEEP_Set(beep_on);
        EXTI_ClearITPendingBit(EXTI_Line13);
    }
}

/* ------------------------------ DHT11 ------------------------------ */
static void DHT11_ModeOut(void)
{
    GPIO_InitTypeDef gi;
    gi.GPIO_Pin   = DHT11_PIN;
    gi.GPIO_Mode  = GPIO_Mode_Out_PP;
    gi.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &gi);
}

static void DHT11_ModeIn(void)
{
    GPIO_InitTypeDef gi;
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
    Delay_us(18000u);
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

/* ------------------------------ emWin 绘制 -------------------------- */
static void GUI_DrawScreen(void)
{
    GUI_SetColor(BgColorTable[bg_idx]);
    GUI_Clear();

    GUI_SetColor(GUI_WHITE);
    GUI_SetFont(GUI_FONT_8X16);

    /* 标题 */
    GUI_DispStringAt("DHT11 + MPU6050", 20, 16);

    /* 温湿度 */
    GUI_DispStringAt("Temp:", 20, 52);
    GUI_DispDec(g_temp, 2);
    GUI_DispStringAt("C", 100, 52);
    GUI_DispStringAt("Humi:", 140, 52);
    GUI_DispDec(g_humi, 2);

    /* 加速度 g */
    GUI_DispStringAt("AX:", 20, 92);
    GUI_DispFloatFix(g_mpu.ax, 6, 2);
    GUI_DispStringAt("AY:", 100, 92);
    GUI_DispFloatFix(g_mpu.ay, 6, 2);
    GUI_DispStringAt("AZ:", 180, 92);
    GUI_DispFloatFix(g_mpu.az, 6, 2);

    /* 陀螺仪 °/s */
    GUI_DispStringAt("GX:", 20, 128);
    GUI_DispFloatFix(g_mpu.gx, 6, 2);
    GUI_DispStringAt("GY:", 100, 128);
    GUI_DispFloatFix(g_mpu.gy, 6, 2);
    GUI_DispStringAt("GZ:", 180, 128);
    GUI_DispFloatFix(g_mpu.gz, 6, 2);

    /* 触摸坐标 */
    GUI_DispStringAt("Touch:", 20, 172);
    GUI_DispDec(g_tp_x, 3);
    GUI_DispChar(',');
    GUI_DispDec(g_tp_y, 3);
}

/* ------------------------------ 主程序 ----------------------------- */
int main(void)
{
    char     cmd;
    uint32_t last_dht_ms = 0u;
    uint32_t last_mpu_ms = 0u;
    uint32_t last_gui_ms = 0u;

    GPIO_Config();
    USART1_Config();
    EXTI_Config();
    DHT11_ModeIn();

    /* SysTick 1ms 定时中断 */
    SysTick_Config(SystemCoreClock / 1000u);

    RGB_Show(0u);
    BEEP_Set(0u);

    /* 触摸屏与 MPU6050 初始化 */
    TP_Init();
    MPU6050_Init();

    /* emWin 初始化（内部完成 LCD 控制器初始化） */
    GUI_Init();

    while (1)
    {
        /* ---------- 串口命令 ---------- */
        if (g_rx_flag != 0u)
        {
            g_rx_flag = 0u;
            cmd = g_rx_char;

            switch (cmd)
            {
                case '1':
                    lamp_on = 1u;
                    color   = 0u;
                    last_color_ms = millis();
                    RGB_Show(ColorTable[color]);
                    break;

                case '2':
                    lamp_on = 0u;
                    RGB_Show(0u);
                    break;

                case '3':
                    beep_on = 1u;
                    BEEP_Set(1u);
                    break;

                case '4':
                    beep_on = 0u;
                    BEEP_Set(0u);
                    break;

                default:
                    break;
            }
        }

        /* ---------- RGB 500ms 七色循环 ---------- */
        if (lamp_on != 0u)
        {
            if ((millis() - last_color_ms) >= COLOR_PERIOD_MS)
            {
                last_color_ms += COLOR_PERIOD_MS;
                color++;
                if (color >= COLOR_NUM) { color = 0u; }
                RGB_Show(ColorTable[color]);
            }
        }

        /* ---------- DHT11 1.5s 周期采集 ---------- */
        if ((millis() - last_dht_ms) >= DHT_PERIOD_MS)
        {
            last_dht_ms = millis();
            (void)DHT11_Read(&g_humi, &g_temp);
        }

        /* ---------- MPU6050 200ms 周期采集 ---------- */
        if ((millis() - last_mpu_ms) >= MPU_PERIOD_MS)
        {
            last_mpu_ms = millis();
            (void)MPU6050_ReadData(&g_mpu);
        }

        /* ---------- K1 切换背景色 ---------- */
        if (k1_flag != 0u)
        {
            k1_flag = 0u;
            bg_idx++;
            if (bg_idx >= BG_NUM) { bg_idx = 0u; }
        }

        /* ---------- 触摸屏：按下边沿切换背景色 ---------- */
        g_tp_down = TP_GetPoint(&g_tp_x, &g_tp_y);
        if (g_tp_down != 0u && g_tp_last == 0u)
        {
            bg_idx++;
            if (bg_idx >= BG_NUM) { bg_idx = 0u; }
        }
        g_tp_last = g_tp_down;

        /* ---------- 周期刷新屏幕 ---------- */
        if ((millis() - last_gui_ms) >= GUI_REDRAW_MS)
        {
            last_gui_ms = millis();
            GUI_DrawScreen();
        }
    }
}
