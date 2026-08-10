#include "timer2_csb.h"


void TIM2_Init_csb(u16 arr,u16 psc){
 
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	 RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2,ENABLE);
	
	TIM_TimeBaseInitStructure.TIM_ClockDivision=TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode=TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period=arr;
	TIM_TimeBaseInitStructure.TIM_Prescaler=psc;
  TIM_TimeBaseInit(TIM2,&TIM_TimeBaseInitStructure);
	
	TIM_ITConfig(TIM2,TIM_IT_Update,ENABLE);
	TIM_Cmd(TIM2,ENABLE);
	
	NVIC_InitStructure.NVIC_IRQChannel=TIM2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd=ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0x00;	
	NVIC_InitStructure.NVIC_IRQChannelSubPriority=0x01;
	NVIC_Init(&NVIC_InitStructure);
	
	
}
void TIM2_IRQHandler(void){

if(TIM_GetITStatus(TIM2,TIM_IT_Update)==SET){
	  
    TIM2_Flag_csb=1;
  }
    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
}


