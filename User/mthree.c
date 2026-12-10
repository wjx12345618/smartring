/**
  ******************************************************************************
  * @file    k1k2.c
  * @brief   野火 F103 指南者（STM32F103VET6）
  *          K1 控制 RGB 七色灯连续变化（再按一次熄灭）
  *          K2 控制蜂鸣器常鸣（再按一次停止）
  ******************************************************************************
  * 硬件连接（依据《野火_指南者原理图_2020-05-06.pdf》）
  *
  *   RGB 全彩灯（共阳极接 3V3，引脚输出低电平点亮）
  *       PB5 -- 470R -- R
  *       PB0 -- 330R -- G
  *       PB1 -- 100R -- B
  *
  *   独立按键（外部 4.7k 上拉，按下为低电平）
  *       KEY1 -- PA0
  *       KEY2 -- PC13
  *
  *   蜂鸣器（S8550 PNP 驱动，PA8 输出低电平导通）
  *       PA8 -- 1k -- Q1(S8550) -- BEEP
  ******************************************************************************
  * 实现思路
  *   1. SysTick 产生 1ms 时基，不开中断，主循环查询 COUNTFLAG
  *   2. 每 10ms 扫描一次按键，20ms 消抖，只在按下的瞬间触发一次
  *   3. 灯亮期间每 500ms 切换一种颜色，七色循环
  *   4. 全程非阻塞，按键响应不受颜色切换影响
  ******************************************************************************
  */

#include "stm32f10x.h"

/* ============================== 参数与引脚 ============================== */

#define COLOR_MS        500u                        /* 每种颜色停留 500ms */

#define LED_R_PIN       (1u << 5)                   /* PB5 红 */
#define LED_G_PIN       (1u << 0)                   /* PB0 绿 */
#define LED_B_PIN       (1u << 1)                   /* PB1 蓝 */
#define LED_ALL_PIN     (LED_R_PIN | LED_G_PIN | LED_B_PIN)

#define KEY1_PIN        (1u << 0)                   /* PA0  K1 */
#define KEY2_PIN        (1u << 13)                  /* PC13 K2 */

#define BEEP_PIN        (1u << 8)                   /* PA8  蜂鸣器 */

/* 七色表：红、绿、蓝、黄、青、紫、白（位为 1 表示该通道点亮） */
static const uint16_t ColorTable[7] =
{
    LED_R_PIN,
    LED_G_PIN,
    LED_B_PIN,
    LED_R_PIN | LED_G_PIN,
    LED_G_PIN | LED_B_PIN,
    LED_R_PIN | LED_B_PIN,
    LED_R_PIN | LED_G_PIN | LED_B_PIN
};

/* ================================ 初始化 ================================ */

/**
 * @brief  板级初始化：GPIO 时钟与引脚方向
 */
static void Board_Init(void)
{
    /* GPIOA / GPIOB / GPIOC 的时钟都在 APB2 上 */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN;

    /* PB0 / PB1 / PB5：推挽输出，2MHz
     * CRL 中每个引脚占 4 位，CNF=00、MODE=10(2MHz) -> 0x2
     * PB0 在 bit0~3，PB1 在 bit4~7，PB5 在 bit20~23 */
    GPIOB->CRL &= ~((0xFu << 0) | (0xFu << 4) | (0xFu << 20));
    GPIOB->CRL |=  ((0x2u << 0) | (0x2u << 4) | (0x2u << 20));

    /* PA8：推挽输出，2MHz（CRH 的 bit0~3） */
    GPIOA->CRH &= ~(0xFu << 0);
    GPIOA->CRH |=  (0x2u << 0);

    /* PA0：上拉输入（CNF=10、MODE=00 -> 0x8），板上另有 4.7k 外部上拉 */
    GPIOA->CRL &= ~(0xFu << 0);
    GPIOA->CRL |=  (0x8u << 0);

    /* PC13：上拉输入（CRH 的 bit20~23） */
    GPIOC->CRH &= ~(0xFu << 20);
    GPIOC->CRH |=  (0x8u << 20);

    /* 初始状态：灯全灭、蜂鸣器关闭
     * 共阳极灯和 PNP 三极管都是高电平关闭，用 BSRR 置高 */
    GPIOB->BSRR = LED_ALL_PIN;
    GPIOA->BSRR = BEEP_PIN;
}

/* ================================ 1ms 时基 ================================ */

/**
 * @brief  SysTick 配置为 1ms 周期，不开启中断
 */
static void Tick_Init(void)
{
    SysTick->LOAD = SystemCoreClock / 1000u - 1u;   /* 72MHz / 1000 = 72000 */
    SysTick->VAL  = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

/**
 * @brief  查询是否过了 1ms（读 CTRL 会同时清 COUNTFLAG）
 * @return 1 = 到了 1ms，0 = 还没到
 */
static uint8_t Tick_1ms(void)
{
    return ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) != 0u) ? 1u : 0u;
}

/* ================================ 灯与按键 ================================ */

/**
 * @brief  点亮指定颜色
 * @param  on_mask 需要点亮的通道，如 LED_R_PIN | LED_G_PIN 表示黄色
 * @note   共阳极接法：要点亮的通道写低电平，其余写高电平，BSRR 一次完成
 */
static void RGB_Show(uint16_t on_mask)
{
    uint16_t off_mask = (uint16_t)(~on_mask) & LED_ALL_PIN;

    GPIOB->BSRR = ((uint32_t)on_mask << 16) | off_mask;
}

#define KEY_NONE   0u
#define KEY_1      1u
#define KEY_2      2u

/**
 * @brief  按键扫描（每 10ms 调用一次）
 * @return KEY_NONE / KEY_1 / KEY_2，只在“按下”的瞬间返回一次
 * @note   连续两次判断到同一状态才认为有效，即 20ms 消抖
 */
static uint8_t Key_Scan(void)
{
    static uint8_t cnt1 = 0u, st1 = 0u;     /* K1 的计数与稳定状态 */
    static uint8_t cnt2 = 0u, st2 = 0u;     /* K2 的计数与稳定状态 */
    uint8_t key  = KEY_NONE;
    uint8_t raw1 = ((GPIOA->IDR & KEY1_PIN) == 0u) ? 1u : 0u;
    uint8_t raw2 = ((GPIOC->IDR & KEY2_PIN) == 0u) ? 1u : 0u;

    /* ---- K1 ---- */
    if (raw1 == st1)
    {
        cnt1 = 0u;                          /* 状态没变化，重新计数 */
    }
    else if (++cnt1 >= 2u)
    {
        cnt1 = 0u;
        st1  = raw1;                        /* 确认状态真的改变了 */
        if (st1 != 0u)
        {
            key = KEY_1;                    /* 只在按下时返回，长按不重复触发 */
        }
    }

    /* ---- K2 ---- */
    if (raw2 == st2)
    {
        cnt2 = 0u;
    }
    else if (++cnt2 >= 2u)
    {
        cnt2 = 0u;
        st2  = raw2;
        if ((st2 != 0u) && (key == KEY_NONE))
        {
            key = KEY_2;
        }
    }

    return key;
}

/* ================================= 主函数 ================================= */

int main(void)
{
    uint8_t  lamp_on   = 0u;        /* 0 = 灯灭，1 = 七色循环 */
    uint8_t  beep_on   = 0u;        /* 0 = 蜂鸣器停止，1 = 常鸣 */
    uint8_t  color     = 0u;        /* 当前颜色索引 0~6 */
    uint16_t scan_cnt  = 0u;        /* 按键扫描分频计数 */
    uint16_t color_cnt = 0u;        /* 颜色保持计数 */

    Board_Init();
    Tick_Init();

    RGB_Show(0u);                   /* 上电灯灭 */
    GPIOA->BSRR = BEEP_PIN;         /* 上电蜂鸣器关闭 */

    while (1)
    {
        if (Tick_1ms() == 0u)
        {
            continue;               /* 没到 1ms 就继续等 */
        }

        /* ---------- 每 10ms 扫描一次按键 ---------- */
        if (++scan_cnt >= 10u)
        {
            scan_cnt = 0u;

            switch (Key_Scan())
            {
                case KEY_1:                     /* K1：开始 / 停止七色循环 */
                    lamp_on   = (uint8_t)(!lamp_on);
                    color     = 0u;
                    color_cnt = 0u;
                    RGB_Show((lamp_on != 0u) ? ColorTable[color] : 0u);
                    break;

                case KEY_2:                     /* K2：蜂鸣器常鸣 / 停止 */
                    beep_on = (uint8_t)(!beep_on);
                    if (beep_on != 0u)
                    {
                        GPIOA->BRR  = BEEP_PIN; /* PA8 低电平 -> PNP 导通 -> 响 */
                    }
                    else
                    {
                        GPIOA->BSRR = BEEP_PIN; /* PA8 高电平 -> 关闭 */
                    }
                    break;

                default:
                    break;
            }
        }

        /* ---------- 灯亮时每 500ms 换一种颜色 ---------- */
        if (lamp_on != 0u)
        {
            if (++color_cnt >= COLOR_MS)
            {
                color_cnt = 0u;
                color++;
                if (color >= 7u)
                {
                    color = 0u;
                }
                RGB_Show(ColorTable[color]);
            }
        }
        else
        {
            color_cnt = 0u;                 /* 灯灭时不累计时间 */
        }
    }
}

/* ================================ 备注 ================================
 * 1. 板载蜂鸣器为有源蜂鸣器，给低电平就常鸣；如果换成无源蜂鸣器，
 *    需要 2~4kHz 方波驱动，可以改用 TIM PWM 输出。
 *
 * 2. 想改颜色切换速度，调整 COLOR_MS：400 稍快，200 更快。
 *
 * 3. 想上电就进入七色循环，把 main 里的 lamp_on 初值改成 1u，
 *    并在 while 之前调用一次 RGB_Show(ColorTable[0])。
 * ==================================================================== */
