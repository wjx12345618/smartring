#include "stm32f10x.h"

// ????
#define LED_R_PIN   GPIO_Pin_5
#define LED_R_PORT  GPIOB
#define LED_G_PIN   GPIO_Pin_0
#define LED_G_PORT  GPIOB
#define LED_B_PIN   GPIO_Pin_1
#define LED_B_PORT  GPIOB

void Delay_ms(uint32_t ms)
{
    uint32_t i,j;
    for(i = 0; i < ms; i++)
        for(j = 0; j < 7200; j++);
}

void RGB_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin = LED_R_PIN | LED_G_PIN | LED_B_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // ????(??,????)
    GPIO_SetBits(GPIOB, LED_R_PIN | LED_G_PIN | LED_B_PIN);
}

// ??:0?,1?
void SetRGB(uint8_t r, uint8_t g, uint8_t b)
{
    if(r) GPIO_ResetBits(LED_R_PORT, LED_R_PIN);
    else  GPIO_SetBits(LED_R_PORT, LED_R_PIN);

    if(g) GPIO_ResetBits(LED_G_PORT, LED_G_PIN);
    else  GPIO_SetBits(LED_G_PORT, LED_G_PIN);

    if(b) GPIO_ResetBits(LED_B_PORT, LED_B_PIN);
    else  GPIO_SetBits(LED_B_PORT, LED_B_PIN);
}

int main(void)
{
    RGB_GPIO_Init();
    while(1)
    {
        SetRGB(1,0,0);  //?
        Delay_ms(800);
        SetRGB(0,1,0);  //?
        Delay_ms(800);
        SetRGB(0,0,1);  //?
        Delay_ms(800);
        SetRGB(1,1,0);  //?
        Delay_ms(800);
        SetRGB(1,0,1);  //?
        Delay_ms(800);
        SetRGB(0,1,1);  //?
        Delay_ms(800);
        SetRGB(1,1,1);  //?
        Delay_ms(800);
    }
}