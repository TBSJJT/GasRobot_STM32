#include "csb.h"

/********************************引脚初始化************************************/
void CSB_Init(){

  GPIO_InitTypeDef   CSB_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
	/*echo*/
	CSB_InitStructure.GPIO_Pin = GPIO_Pin_8;            //echo引脚定义
  CSB_InitStructure.GPIO_Mode = GPIO_Mode_IN;         //echo引脚模式选择
	/*trig*/
	CSB_InitStructure.GPIO_Pin = GPIO_Pin_7;            //trig引脚定义
  CSB_InitStructure.GPIO_Mode = GPIO_Mode_OUT;        //trig引脚模式选择
  GPIO_Init(GPIOA, &CSB_InitStructure);               //GPIO初始化
}
/*******************************测距函数****************************************/
int get_Distance(void){
	float distance;                                       //定义距离
  u16 Dis;
  u16 TIM = 0; 
  TIM_Cmd(TIM2, ENABLE);                              //使能中断

	GPIO_SetBits(GPIOA, GPIO_Pin_7);                    //trig引脚置高
  delay_us(200);                                      //延迟200us
  GPIO_ResetBits(GPIOA, GPIO_Pin_7);                  //trig引脚置低
	
	while((!GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_8))&&TIM2_Flag_csb==0); 
  TIM2->CNT = 0; 
	while(GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_8)&&TIM2_Flag_csb==0);
  TIM_Cmd(TIM2, DISABLE);                             //关闭中断
	if(TIM2_Flag_csb==1)
    TIM2_Flag_csb = 0;                               //标志位清0
	
	TIM = TIM_GetCounter(TIM2);                        //获取定时器值
  distance = TIM*0.85;                               //距离计算
	Dis=(int)distance;
  return Dis;                                        //返回距离
	
}


