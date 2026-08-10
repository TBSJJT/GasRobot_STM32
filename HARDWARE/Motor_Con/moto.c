#include "moto.h"
/*****************************************************************************************/
//本程序WCY自己编写，未经允许，不得擅自使用
//电机控制指令集
/*****************************************************************************************/
 void Moto_Init(void)
{
	 GPIO_InitTypeDef  GPIO_InitStructure;
	 
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);//使能GPIOD时钟
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;//100MHz
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; 
  GPIO_Init(GPIOD, &GPIO_InitStructure);
	
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);//使能GPIOC时钟	
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;//100MHz
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; 
  GPIO_Init(GPIOC, &GPIO_InitStructure);
	
		
}


/****************************************全局变量******************************************
int Speed1=0,set_Speed1=-30;
int Speed2=0,set_Speed2=0;
int moto_left=0;
int moto_right=0;


int My_Abs(int x)                                //绝对值函数
{
	if(x<=0) x=-x;
	return x;
}

int16_t Dead_zone(int16_t Moto_pwm , int16_t zone)  //消除死区
{
	if(Moto_pwm<zone)  Moto_pwm=zone;
	return Moto_pwm;
	
}
*****************************************************************************************/

