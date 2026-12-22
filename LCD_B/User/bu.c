/**
  ******************************************************************************
  * @file    bu.c
  * @brief   野火指南者 STM32F103ZE  裸写 LCD 演示（版本 bu）
  *
  *          在 shieryuew（触屏 OFF/ON + 常驻温湿度）基础上增加：
  *            1. MPU6050（软件模拟 I2C: PB6=SCL PB7=SDA）每 20ms 采集加速度，
  *               重力低通 + 波峰检测计步
  *            2. 步数显示在液晶屏上，其余功能保持不变
  *
  *          传感器驱动写法参考现场可运行的例程：
  *            DHT11  -> PE6，用 DWT 周期计数器量高电平宽度（IPU 输入）
  *            MPU6050-> 软件 I2C（开漏 PB6/PB7），先读 WHO_AM_I 确认在总线上
  *
  *          保留功能：
  *            K1(PA0) 切换 RGB 七色循环；K2(PC13) 只管蜂鸣器
  *            触屏 OFF/ON 控制系统(RGB+蜂鸣)总开关；DHT11 常驻温湿度
  *
  *          硬件引脚（依原理图 2020-05-06）：
  *            RGB  -> PB5(R) / PB0(G) / PB1(B)  共阳，低电平点亮
  *            BEEP -> PA8  NPN 高电平导通响
  *            DHT11 -> PE6
  *            MPU6050 -> SCL=PB6 SDA=PB7 AD0 接地 地址 0x68
  *            K1 -> PA0  K2 -> PC13
  *            触摸 XPT2046: CLK=PE0 DIN=PE2 DOUT=PE3 CS=PD13 IRQ=PE4
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "lcd.h"
#include "xpt2046.h"
#include "mpu6050.h"
#include <math.h>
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
#define DHT_PERIOD_MS   2000u   /* DHT11 有效时 2s 刷新 */
#define DHT_RETRY_MS    500u    /* DHT11 失败时 0.5s 重试 */
#define MPU_PERIOD_MS   20u     /* 20ms 采一次加速度，和例程一致 */
#define MPU_RETRY_MS    2000u
#define STEP_MIN_MS     260u    /* 两次计步最小间隔 */

#define CLR_R           0x01u
#define CLR_G           0x02u
#define CLR_B           0x04u

/* 屏幕坐标 */
#define VAL_TEMP_X      88u
#define VAL_TEMP_Y      56u
#define VAL_HUMI_X      88u
#define VAL_HUMI_Y      90u
#define VAL_STEP_X      88u
#define VAL_STEP_Y      124u

/* 触屏按钮区域 */
#define BTN_OFF_X       16u
#define BTN_ON_X        136u
#define BTN_Y           160u
#define BTN_W           88u
#define BTN_H           56u

/* ------------------------------ 延时相关 ----------------------------- */
#define DEMCR_REG       (*(volatile uint32_t *)0xE000EDFCUL)
#define DWT_CTRL_REG    (*(volatile uint32_t *)0xE0001000UL)
#define DWT_CYCCNT_REG  (*(volatile uint32_t *)0xE0001004UL)
#define CYCLES_PER_US   (SystemCoreClock / 1000000u)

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
volatile uint32_t g_tick_ms = 0u;

static volatile uint8_t k1_flag   = 0u;

static uint8_t  g_temp = 0u;
static uint8_t  g_humi = 0u;
static uint8_t  dht_ok = 0u;

static uint8_t  mpu_ok   = 0u;
static uint8_t  mpu_err_cnt = 0u;

static uint8_t  lamp_on    = 0u;
static uint8_t  color      = 0u;
static uint32_t last_color_ms = 0u;

static uint8_t  beep_on   = 0u;
static uint8_t  sys_on    = 1u;

/* 计步：重力低通 + 波峰检测（同例程） */
static float    s_gravity = 16384.0f;
static uint8_t  s_step_first = 1u;
static uint8_t  s_step_peak  = 0u;
static uint32_t s_last_step_ms = 0u;
static uint32_t step_count = 0u;

static uint16_t tp_x = 0u;
static uint16_t tp_y = 0u;
static uint8_t  tp_down = 0u;
static uint8_t  tp_last = 0u;

/* 界面局部刷新标志 */
static uint8_t  temp_dirty   = 0u;
static uint8_t  humi_dirty   = 0u;
static uint8_t  step_dirty   = 0u;
static uint8_t  status_dirty = 0u;
static uint8_t  sys_dirty    = 0u;

/* ------------------------------ DWT 周期计数器 ------------------------ */
static void DWT_Init(void)
{
    DEMCR_REG      |= (1UL << 24);          /* TRCENA = 1 */
    DWT_CYCCNT_REG  = 0u;
    DWT_CTRL_REG   |= 1UL;                  /* CYCCNTENA = 1 */
}

/* ------------------------------ SysTick ----------------------------- */
void SysTick_Handler(void)
{
    g_tick_ms++;
}

/* ------------------------------ RGB / 蜂鸣器 ------------------------- */
static void RGB_Show(uint8_t c)
{
    uint16_t set_mask  = 0u;
    uint16_t clr_mask  = 0u;

    if ((c & CLR_R) != 0u) { clr_mask |= RGB_R_PIN; } else { set_mask |= RGB_R_PIN; }
    if ((c & CLR_G) != 0u) { clr_mask |= RGB_G_PIN; } else { set_mask |= RGB_G_PIN; }
    if ((c & CLR_B) != 0u) { clr_mask |= RGB_B_PIN; } else { set_mask |= RGB_B_PIN; }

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

void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        k1_flag = 1u;
        EXTI_ClearITPendingBit(EXTI_Line0);
    }
}

void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line13) != RESET)
    {
        beep_on = (uint8_t)(!beep_on);
        EXTI_ClearITPendingBit(EXTI_Line13);
    }
}

/* ------------------------------ DHT11 (PE6) -------------------------- */
static uint8_t DHT11_ReadPin(void)
{
    return ((DHT11_PORT->IDR & DHT11_PIN) != 0u) ? 1u : 0u;
}

static void DHT11_SetOutput(void)
{
    GPIO_InitTypeDef gi;

    gi.GPIO_Pin   = DHT11_PIN;
    gi.GPIO_Mode  = GPIO_Mode_Out_PP;
    gi.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &gi);
}

static void DHT11_SetInput(void)
{
    GPIO_InitTypeDef gi;

    gi.GPIO_Pin  = DHT11_PIN;
    gi.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(DHT11_PORT, &gi);
}

static void DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);
    DHT11_SetInput();
}

/* 等引脚变为 level，超时 timeout_us 返回 0 */
static uint8_t DHT11_WaitLevel(uint8_t level, uint16_t timeout_us)
{
    uint32_t start;
    uint32_t limit;
    uint32_t guard = 200000u;

    start = DWT_CYCCNT_REG;
    limit = (uint32_t)timeout_us * CYCLES_PER_US;

    while (DHT11_ReadPin() != level)
    {
        if ((uint32_t)(DWT_CYCCNT_REG - start) >= limit)
        {
            return 0u;
        }
        if (--guard == 0u)
        {
            return 0u;
        }
    }
    return 1u;
}

/* 成功返回 1，校验失败/无应答返回 0 */
static uint8_t DHT11_Read(uint8_t * humi, uint8_t * temp)
{
    uint8_t  data[5];
    uint8_t  i;
    uint8_t  j;
    uint8_t  value;
    uint8_t  checksum;
    uint32_t high_start;
    uint32_t high_cycles;

    data[0] = 0u; data[1] = 0u; data[2] = 0u; data[3] = 0u; data[4] = 0u;

    /* 主机拉低至少 18ms 作为起始信号 */
    DHT11_SetOutput();
    GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
    {
        uint32_t t0 = g_tick_ms;
        while ((uint32_t)(g_tick_ms - t0) < 20u) { ; }
    }

    /* 释放总线，等待传感器响应: 80us 低 -> 80us 高 -> 80us 低 */
    DHT11_SetInput();

    if (DHT11_WaitLevel(0u, 120u) == 0u) { return 0u; }
    if (DHT11_WaitLevel(1u, 120u) == 0u) { return 0u; }
    if (DHT11_WaitLevel(0u, 120u) == 0u) { return 0u; }

    /* 连续读 40 位，高位在前；高电平 ~26us 为 0，~70us 为 1 */
    for (i = 0u; i < 5u; i++)
    {
        value = 0u;
        for (j = 0u; j < 8u; j++)
        {
            if (DHT11_WaitLevel(1u, 100u) == 0u) { return 0u; }

            high_start = DWT_CYCCNT_REG;
            if (DHT11_WaitLevel(0u, 100u) == 0u) { return 0u; }
            high_cycles = (uint32_t)(DWT_CYCCNT_REG - high_start);

            value <<= 1;
            if (high_cycles >= (50u * CYCLES_PER_US))
            {
                value |= 0x01u;
            }
        }
        data[i] = value;
    }

    checksum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
    if (checksum != data[4])
    {
        return 0u;
    }
    if ((data[0] > 100u) || (data[2] > 80u))
    {
        return 0u;
    }

    *humi = data[0];
    *temp = data[2];
    return 1u;
}

/* ------------------------------ 计步 -------------------------------- */
/* 每 20ms 调用一次：合加速度偏离重力基线形成波峰再回落，记一步 */
static void Step_Task(uint32_t now)
{
    int16_t ax;
    int16_t ay;
    int16_t az;
    float fx;
    float fy;
    float fz;
    float mag;
    float delta;
    float high_th;
    float low_th;

    if (MPU6050_ReadAccel(&ax, &ay, &az) == 0u)
    {
        if (mpu_err_cnt < 3u) { mpu_err_cnt++; }
        if (mpu_err_cnt >= 3u)
        {
            mpu_ok = 0u;
            status_dirty = 1u;
        }
        return;
    }
    mpu_err_cnt = 0u;

    fx = (float)ax;
    fy = (float)ay;
    fz = (float)az;
    mag = sqrtf(fx * fx + fy * fy + fz * fz);

    /* 全 0 或饱和数据不参与计步 */
    if ((mag < 1000.0f) || (mag > 60000.0f))
    {
        return;
    }
    if (s_step_first != 0u)
    {
        s_step_first = 0u;
        s_gravity = mag;
        s_step_peak = 0u;
        return;
    }

    s_gravity += (mag - s_gravity) * 0.08f;
    delta = mag - s_gravity;
    high_th = s_gravity * 0.12f;
    low_th  = s_gravity * 0.035f;

    if (s_step_peak == 0u)
    {
        if (delta > high_th)
        {
            s_step_peak = 1u;
        }
    }
    else
    {
        if (delta < low_th)
        {
            s_step_peak = 0u;
            if ((uint32_t)(now - s_last_step_ms) >= STEP_MIN_MS)
            {
                s_last_step_ms = now;
                step_count++;
                step_dirty = 1u;
            }
        }
    }
}

/* ------------------------------ 绘图辅助 ---------------------------- */
static void DrawButton(uint16_t x, const char * label, uint8_t active)
{
    uint16_t bg = active ? LCD_GREEN : 0x2020u;
    uint16_t fg = active ? LCD_BLACK : LCD_WHITE;

    LCD_FillRect(x, BTN_Y, BTN_W, BTN_H, bg);
    LCD_DrawRect(x, BTN_Y, BTN_W, BTN_H, fg);
    LCD_DrawString(x + (BTN_W - 16u * (uint16_t)strlen(label)) / 2u,
                   BTN_Y + (BTN_H - 24u) / 2u, label, fg, bg);
}

/* 右对齐显示无符号数，高位补空格（不补 0） */
static void ShowNumRight(uint16_t x, uint16_t y, uint32_t v, uint8_t len,
                         uint16_t fg, uint16_t bg)
{
    char    buf[10];
    uint8_t n = 0u;
    uint8_t i;

    if (v == 0u) { buf[n++] = '0'; }
    while ((v > 0u) && (n < len))
    {
        buf[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    for (i = 0u; i < len; i++)
    {
        char ch;
        if (i < (uint8_t)(len - n)) { ch = ' '; }
        else { ch = buf[len - 1u - i]; }
        LCD_DrawChar(x + (uint16_t)i * 16u, y, ch, fg, bg);
    }
}

static void DrawEnvValues(void)
{
    ShowNumRight(VAL_TEMP_X, VAL_TEMP_Y, (uint32_t)g_temp, 2u, LCD_WHITE, LCD_BLACK);
    ShowNumRight(VAL_HUMI_X, VAL_HUMI_Y, (uint32_t)g_humi, 2u, LCD_WHITE, LCD_BLACK);
}

static void DrawSteps(void)
{
    ShowNumRight(VAL_STEP_X, VAL_STEP_Y, step_count, 5u, LCD_WHITE, LCD_BLACK);
}

static void DrawStatus(void)
{
    char line[14];

    line[0] = 'D'; line[1] = 'H'; line[2] = 'T'; line[3] = ':';
    line[4] = (dht_ok != 0u) ? 'O' : 'E'; line[5] = (dht_ok != 0u) ? 'K' : 'R';
    line[6] = ' ';
    line[7] = 'M'; line[8] = 'P'; line[9] = 'U'; line[10] = ':';
    line[11] = (mpu_ok != 0u) ? 'O' : 'E'; line[12] = (mpu_ok != 0u) ? 'K' : 'R';
    line[13] = '\0';

    LCD_DrawString(16, 272, line, LCD_CYAN, LCD_BLACK);
}

static void DrawSysLine(void)
{
    if (sys_on != 0u)
    {
        LCD_DrawString(16, 236, "SYS: ON ", LCD_WHITE, LCD_BLACK);
    }
    else
    {
        LCD_DrawString(16, 236, "SYS: OFF", LCD_WHITE, LCD_BLACK);
    }
}

static void DrawButtons(void)
{
    DrawButton(BTN_OFF_X, "OFF", sys_on == 0u);
    DrawButton(BTN_ON_X,  "ON",  sys_on != 0u);
}

static void DrawScreen(void)
{
    LCD_Clear(LCD_BLACK);

    LCD_DrawString(16, 16, "DHT11+MPU6050", LCD_WHITE, LCD_BLACK);
    LCD_DrawString(16, VAL_TEMP_Y, "TEMP:", LCD_WHITE, LCD_BLACK);
    LCD_DrawString(16, VAL_HUMI_Y, "HUMI:", LCD_WHITE, LCD_BLACK);
    LCD_DrawString(16, VAL_STEP_Y, "STEP:", LCD_WHITE, LCD_BLACK);

    DrawEnvValues();
    DrawSteps();
    DrawButtons();
    DrawSysLine();
    DrawStatus();
}

/* ------------------------------ 触屏判断 ---------------------------- */
static uint8_t InRect(uint16_t px, uint16_t py, uint16_t x, uint16_t y,
                      uint16_t w, uint16_t h)
{
    return (px >= x && px < (uint16_t)(x + w) && py >= y && py < (uint16_t)(y + h)) ? 1u : 0u;
}

/* ------------------------------ 主程序 ----------------------------- */
int main(void)
{
    uint32_t last_dht_ms = 0u;
    uint32_t last_mpu_ms = 0u;
    uint32_t last_mpu_try_ms = 0u;
    uint8_t  humi;
    uint8_t  temp;

    GPIO_Config();
    EXTI_Config();
    DHT11_Init();

    SysTick_Config(SystemCoreClock / 1000u);
    DWT_Init();

    RGB_Show(0u);
    BEEP_Set(0u);

    LCD_Init();
    TP_Init();

    mpu_ok = MPU6050_Init();
    last_mpu_try_ms = g_tick_ms;

    /* 开机先读一次 DHT11，让屏幕直接显示 */
    if (DHT11_Read(&humi, &temp) != 0u)
    {
        g_humi  = humi;
        g_temp  = temp;
        dht_ok  = 1u;
    }

    DrawScreen();

    while (1)
    {
        uint32_t now = g_tick_ms;

        /* ---------- K1：切换 RGB 七色循环开关 ---------- */
        if (k1_flag != 0u)
        {
            k1_flag = 0u;
            lamp_on = (uint8_t)(!lamp_on);
            color   = 0u;
            last_color_ms = now;
            RGB_Show((lamp_on != 0u) ? ColorTable[color] : 0u);
        }

        /* ---------- RGB 循环：总开关 sys_on 打开后才允许 ---------- */
        if ((sys_on != 0u) && (lamp_on != 0u))
        {
            if ((now - last_color_ms) >= COLOR_PERIOD_MS)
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

        /* ---------- 蜂鸣器：总开关 + K2 共同决定 ---------- */
        BEEP_Set((sys_on != 0u) && (beep_on != 0u));

        /* ---------- DHT11：有效 2s 刷新，无效 0.5s 重试 ---------- */
        if ((uint32_t)(now - last_dht_ms) >= ((dht_ok != 0u) ? DHT_PERIOD_MS : DHT_RETRY_MS))
        {
            last_dht_ms = now;
            if (DHT11_Read(&g_humi, &g_temp) != 0u)
            {
                if (dht_ok == 0u) { dht_ok = 1u; status_dirty = 1u; }
                temp_dirty = 1u;
                humi_dirty = 1u;
            }
            else
            {
                if (dht_ok != 0u) { dht_ok = 0u; status_dirty = 1u; }
            }
        }

        /* ---------- MPU6050 每 20ms 采一次并计步 ---------- */
        if ((uint32_t)(now - last_mpu_ms) >= MPU_PERIOD_MS)
        {
            last_mpu_ms = now;
            if (mpu_ok != 0u)
            {
                Step_Task(now);
            }
        }

        /* ---------- MPU6050 不在线：每 2s 重新探测初始化 ---------- */
        if ((mpu_ok == 0u) && ((uint32_t)(now - last_mpu_try_ms) >= MPU_RETRY_MS))
        {
            last_mpu_try_ms = now;
            if (MPU6050_Init() != 0u)
            {
                mpu_ok = 1u;
                mpu_err_cnt = 0u;
                s_step_first = 1u;
                s_step_peak  = 0u;
                status_dirty = 1u;
            }
        }

        /* ---------- 触屏 OFF / ON 按钮（按下边沿） ---------- */
        tp_down = TP_GetPoint(&tp_x, &tp_y);
        if ((tp_down != 0u) && (tp_last == 0u))
        {
            uint8_t new_sys = sys_on;
            if (InRect(tp_x, tp_y, BTN_OFF_X, BTN_Y, BTN_W, BTN_H))
            {
                new_sys = 0u;
            }
            else if (InRect(tp_x, tp_y, BTN_ON_X, BTN_Y, BTN_W, BTN_H))
            {
                new_sys = 1u;
            }
            if (new_sys != sys_on)
            {
                sys_on = new_sys;
                sys_dirty = 1u;
            }
        }
        tp_last = tp_down;

        /* ---------- 局部刷新 ---------- */
        if (temp_dirty != 0u)
        {
            temp_dirty = 0u;
            ShowNumRight(VAL_TEMP_X, VAL_TEMP_Y, (uint32_t)g_temp, 2u, LCD_WHITE, LCD_BLACK);
        }
        if (humi_dirty != 0u)
        {
            humi_dirty = 0u;
            ShowNumRight(VAL_HUMI_X, VAL_HUMI_Y, (uint32_t)g_humi, 2u, LCD_WHITE, LCD_BLACK);
        }
        if (step_dirty != 0u)
        {
            step_dirty = 0u;
            DrawSteps();
        }
        if (status_dirty != 0u)
        {
            status_dirty = 0u;
            DrawStatus();
        }
        if (sys_dirty != 0u)
        {
            sys_dirty = 0u;
            DrawButtons();
            DrawSysLine();
        }
    }
}
