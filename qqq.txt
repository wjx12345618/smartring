#include "stm32f10x.h"

void Delay_ms(uint32_t ms)
{
	uint32_t i,j;
	for(i = ms; i > 0; i--)
		for(j = 7200; j > 0; j--);
}

void BEEP_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_8;
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStruct);
	
	GPIO_ResetBits(GPIOA, GPIO_Pin_8);
}

#define BEEP_ON()   GPIO_SetBits(GPIOA, GPIO_Pin_8)
#define BEEP_OFF()  GPIO_ResetBits(GPIOA, GPIO_Pin_8)

//????:??500ms,??200ms,??150ms
void Beep_3Long3Short(void)
{
	//???
	BEEP_ON(); Delay_ms(500); BEEP_OFF(); Delay_ms(150);
	BEEP_ON(); Delay_ms(500); BEEP_OFF(); Delay_ms(150);
	BEEP_ON(); Delay_ms(500); BEEP_OFF(); Delay_ms(150);
	//???
	BEEP_ON(); Delay_ms(200); BEEP_OFF(); Delay_ms(150);
	BEEP_ON(); Delay_ms(200); BEEP_OFF(); Delay_ms(150);
	BEEP_ON(); Delay_ms(200); BEEP_OFF(); Delay_ms(150);
}

int main(void)
{
	BEEP_Init();
	while(1)
	{
		Beep_3Long3Short();
		Delay_ms(2000); //???????2?,??
	}
}