/**
  ******************************************************************************
  * @file    k1k2.c
  * @brief   野火指南者 STM32F103VET6
  *          K1：按一下，RGB 七色灯开始循环变色；再按一下，灯灭
  *          K2：按一下，蜂鸣器常鸣；再按一下，蜂鸣器停止
  ******************************************************************************
  * 硬件连接（依据《野火_指南者原理图_2020-05-06.pdf》）
  *
  *   RGB 全彩灯（共阳极接 3V3，引脚输出低电平点亮）
  *       PB5 -- 470R -- R
  *       PB0 -- 330R -- G
  *       PB1 -- 100R -- B
  *
  *   独立按键（4.7k 上拉到 3V3，按下接地 = 低电平）
  *       KEY1 -- PA0
  *       KEY2 -- PC13
  *
  *   蜂鸣器（S8550 PNP 驱动，PA8 输出低电平导通鸣叫）
  *       PA8 -- 1k -- Q1(S8550) -- BEEP
  ******************************************************************************
  * 实现思路
  *   1. SysTick 做 1ms 时基（不开中断），主循环查询 COUNTFLAG
  *   2. 每 10ms 扫描一次按键，连续 2 次一致（20ms 消抖）才认，只在按下瞬间触发
  *   3. 灯亮期间每 500ms 换一种颜色，七色循环
  *   4. 全程非阻塞：变色过程中按 K2，蜂鸣器立刻响应
  ******************************************************************************
  */
#include "stm32f10x.h"

/* ------------------------------- 参数 ------------------------------- */
#define COLOR_MS        500u        /* 每种颜色保持的时间，单位 ms */
#define SCAN_MS         10u         /* 按键扫描周期，单位 ms */
#define DEBOUNCE_CNT    2u          /* 连续 2 次读到同一状态才认为稳定 */

/* ------------------------------- 引脚 ------------------------------- */
#define RGB_PORT        GPIOB
#define RGB_R_PIN       GPIO_Pin_5  /* 红 */
#define RGB_G_PIN       GPIO_Pin_0  /* 绿 */
#define RGB_B_PIN       GPIO_Pin_1  /* 蓝 */
#define RGB_ALL_PIN     (RGB_R_PIN | RGB_G_PIN | RGB_B_PIN)

#define KEY1_PORT       GPIOA
#define KEY1_PIN        GPIO_Pin_0  /* K1 */

#define KEY2_PORT       GPIOC
#define KEY2_PIN        GPIO_Pin_13 /* K2 */

#define BEEP_PORT       GPIOA
#define BEEP_PIN        GPIO_Pin_8  /* 蜂鸣器 */

/* ----------------------------- 七色定义 ----------------------------- */
#define CLR_R           0x01u       /* 位为 1 表示该通道点亮 */
#define CLR_G           0x02u
#define CLR_B           0x04u

/* 红、绿、蓝、黄、青、品红、白 */
static const uint8_t ColorTable[7] =
{
    CLR_R,
    CLR_G,
    CLR_B,
    (uint8_t)(CLR_R | CLR_G),
    (uint8_t)(CLR_G | CLR_B),
    (uint8_t)(CLR_R | CLR_B),
    (uint8_t)(CLR_R | CLR_G | CLR_B)
};

/* ---------------------------- 按键返回值 ---------------------------- */
#define KEY_NONE        0u
#define KEY_1           1u
#define KEY_2           2u

/* ============================== 初始化 ============================== */
/**
  * @brief  板级初始化：GPIO 时钟与引脚方向
  */
static void Board_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* GPIOA / GPIOB / GPIOC 的时钟都在 APB2 上 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC, ENABLE);

    /* RGB 三路：推挽输出。共阳极，先输出高电平 = 灯灭 */
    GPIO_InitStructure.GPIO_Pin   = RGB_ALL_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &GPIO_InitStructure);
    GPIO_SetBits(RGB_PORT, RGB_ALL_PIN);

    /* 蜂鸣器：推挽输出，先输出高电平 = PNP 截止，不响 */
    GPIO_InitStructure.GPIO_Pin = BEEP_PIN;
    GPIO_Init(BEEP_PORT, &GPIO_InitStructure);
    GPIO_SetBits(BEEP_PORT, BEEP_PIN);

    /* 按键：上拉输入（板上还有 4.7k 外部上拉），松开为高、按下为低 */
    GPIO_InitStructure.GPIO_Pin  = KEY1_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = KEY2_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);
}

/* ============================== 1ms 时基 ============================== */
/**
  * @brief  SysTick 配置成 1ms 周期，不打开中断
  */
static void Tick_Init(void)
{
    SysTick->LOAD = (uint32_t)(SystemCoreClock / 1000u) - 1u;   /* 72MHz / 1000 = 72000 */
    SysTick->VAL  = 0u;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
}

/**
  * @brief  查询是否又过了 1ms（读 CTRL 会顺带清 COUNTFLAG）
  * @retval 1 = 到了 1ms，0 = 还没到
  */
static uint8_t Tick_1ms(void)
{
    if ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) != 0u)
    {
        return 1u;
    }
    return 0u;
}

/* =============================== 执行器 =============================== */
/**
  * @brief  按颜色表点亮 RGB 灯
  * @param  color 颜色位组合，0 表示三路全灭
  * @note   共阳极：要点亮的通道拉低，其余拉高
  */
static void RGB_Show(uint8_t color)
{
    uint16_t set_mask = 0u;     /* 需要拉高（灭）的引脚 */
    uint16_t clr_mask = 0u;     /* 需要拉低（亮）的引脚 */

    if ((color & CLR_R) != 0u) { clr_mask |= RGB_R_PIN; } else { set_mask |= RGB_R_PIN; }
    if ((color & CLR_G) != 0u) { clr_mask |= RGB_G_PIN; } else { set_mask |= RGB_G_PIN; }
    if ((color & CLR_B) != 0u) { clr_mask |= RGB_B_PIN; } else { set_mask |= RGB_B_PIN; }

    GPIO_SetBits(RGB_PORT, set_mask);
    GPIO_ResetBits(RGB_PORT, clr_mask);
}

/**
  * @brief  蜂鸣器开（PNP 三极管，基极低电平导通）
  */
static void Beep_On(void)
{
    GPIO_ResetBits(BEEP_PORT, BEEP_PIN);
}

/**
  * @brief  蜂鸣器关
  */
static void Beep_Off(void)
{
    GPIO_SetBits(BEEP_PORT, BEEP_PIN);
}

/* =============================== 按键扫描 =============================== */
/**
  * @brief  按键扫描，每 10ms 调用一次
  * @retval KEY_NONE / KEY_1 / KEY_2，只在“按下”的瞬间返回一次，长按不重复
  */
static uint8_t Key_Scan(void)
{
    static uint8_t cnt1 = 0u, stable1 = 0u;     /* K1 的消抖计数与稳定状态 */
    static uint8_t cnt2 = 0u, stable2 = 0u;     /* K2 的消抖计数与稳定状态 */

    uint8_t key  = KEY_NONE;
    uint8_t raw1 = (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == Bit_RESET) ? 1u : 0u;
    uint8_t raw2 = (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == Bit_RESET) ? 1u : 0u;

    /* ---- K1 ---- */
    if (raw1 == stable1)
    {
        cnt1 = 0u;                              /* 状态没变，重新计数 */
    }
    else if (++cnt1 >= DEBOUNCE_CNT)
    {
        cnt1    = 0u;
        stable1 = raw1;                         /* 确认状态真的变了 */
        if (stable1 != 0u)
        {
            key = KEY_1;                        /* 只上报按下沿 */
        }
    }

    /* ---- K2 ---- */
    if (raw2 == stable2)
    {
        cnt2 = 0u;
    }
    else if (++cnt2 >= DEBOUNCE_CNT)
    {
        cnt2    = 0u;
        stable2 = raw2;
        if ((stable2 != 0u) && (key == KEY_NONE))
        {
            key = KEY_2;
        }
    }

    return key;
}

/* ================================ 主函数 ================================ */
int main(void)
{
    uint8_t  lamp_on   = 0u;        /* 0 = 灯灭，1 = 七色循环中 */
    uint8_t  beep_on   = 0u;        /* 0 = 蜂鸣器停，1 = 常鸣 */
    uint8_t  color     = 0u;        /* 当前颜色索引 0~6 */
    uint8_t  key;
    uint16_t scan_cnt  = 0u;        /* 按键扫描分频 */
    uint16_t color_cnt = 0u;        /* 颜色保持计时 */

    Board_Init();
    Tick_Init();
    RGB_Show(0u);                   /* 上电：灯灭 */
    Beep_Off();                     /* 上电：蜂鸣器不响 */

    while (1)
    {
        if (Tick_1ms() == 0u)
        {
            continue;               /* 没到 1ms，继续等 */
        }

        /* ---------- 每 10ms 扫一次按键 ---------- */
        if (++scan_cnt >= SCAN_MS)
        {
            scan_cnt = 0u;
            key = Key_Scan();

            if (key == KEY_1)
            {
                /* K1：灯开 / 关 切换 */
                lamp_on = (lamp_on == 0u) ? 1u : 0u;
                color     = 0u;
                color_cnt = 0u;
                RGB_Show((lamp_on != 0u) ? ColorTable[0] : 0u);
            }
            else if (key == KEY_2)
            {
                /* K2：蜂鸣器响 / 停 切换 */
                beep_on = (beep_on == 0u) ? 1u : 0u;
                if (beep_on != 0u)
                {
                    Beep_On();
                }
                else
                {
                    Beep_Off();
                }
            }
            else
            {
                /* 无按键 */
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
                    color = 0u;     /* 七色循环 */
                }
                RGB_Show(ColorTable[color]);
            }
        }
        else
        {
            color_cnt = 0u;         /* 灯灭时不计时 */
        }
    }
}

/* ================================ 说明 ================================
 * 1. 想改变色速度：改 COLOR_MS，200 更快，1000 更慢。
 * 2. 想改变颜色顺序：调 ColorTable 里的 7 项顺序即可。
 * 3. 灯亮时按 K2，蜂鸣器立刻响，变色不受影响（非阻塞）。
 * 4. 板载为有源蜂鸣器，给低电平就常鸣；若换上无源蜂鸣器，
 *    需要用 TIM 输出 2~4kHz 方波，这个工程里没有添加 tim 驱动库。
 * ==================================================================== */
