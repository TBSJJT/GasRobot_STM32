#include "timer4.h"

void TIM4_Init(u32 arr,u32 psc)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4,ENABLE);  ///使能TIM2时钟
	
    TIM_TimeBaseInitStructure.TIM_Period = arr; 	//自动重装载值
	TIM_TimeBaseInitStructure.TIM_Prescaler=psc;  //定时器分频
	TIM_TimeBaseInitStructure.TIM_CounterMode=TIM_CounterMode_Up; //向上计数模式
	TIM_TimeBaseInitStructure.TIM_ClockDivision=TIM_CKD_DIV1; 
	
	TIM_TimeBaseInit(TIM4,&TIM_TimeBaseInitStructure);//初始化TIM2
	
	TIM_ITConfig(TIM4,TIM_IT_Update,ENABLE); //允许定时器2更新中断
	TIM_Cmd(TIM4,ENABLE); //使能定时器2
	
	NVIC_InitStructure.NVIC_IRQChannel=TIM4_IRQn; //定时器2中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0x00; //抢占优先级1
	NVIC_InitStructure.NVIC_IRQChannelSubPriority=0x02; //子优先级2
	NVIC_InitStructure.NVIC_IRQChannelCmd=ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}	
int x_flag=0,last_s1;
int pulse_x=0,set_x=0;
int pwm4_t=0;
void TIM4_IRQHandler(void)             
{	
	if(TIM_GetITStatus(TIM4,TIM_IT_Update)==SET) //溢出中断
	{			
			if(set_x>2000)  set_x=2000;
			if(set_x<-2000) set_x=-2000; //电机位置保护
		
			pwm4_t++;

		if(pwm4_t<=1)	
	{		
			if(x_flag) 
		{
			last_s1=s1;
			s1=1; 
		if(d1==1&&last_s1==0)	pulse_x++;
		if(d1==0&&last_s1==0)	pulse_x--;		
		}	
		
	}
	
		else        	  
		{
			if(x_flag) 
			{
				s1=0;
			}
		}
		
		if(pulse_x==set_x) x_flag=0;
		else x_flag=1;

		if(pulse_x<set_x)  d1=1;
		if(pulse_x>set_x)  d1=0;
	  if(pwm4_t==2) pwm4_t=0;

	TIM_ClearITPendingBit(TIM4,TIM_IT_Update);  //清除中断标志位
 }	
}



