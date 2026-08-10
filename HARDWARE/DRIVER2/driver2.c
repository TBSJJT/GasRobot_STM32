#include "driver2.h"
u8 rcr_remainder2;   //重复计数余数部分
u8 is_rcr_finish2=1; //重复计数器是否设置完成
long rcr_integer2;	//重复计数整数部分
long target_pos2=0;  //有符号方向
long current_pos2=0; //有符号方向
DIR_Type2 motor_dir2=CW2;//顺时针
/********** 驱动器 端口定义 **************
//DRIVER_DIR   PE15 
//STEP_PULSE   PE14 (TIM1_CH4  DCMI_D1)
******************************************/
void Driver_Init2(void)
{
	GPIO_InitTypeDef  GPIO_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);//使能GPIOE时钟
 
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15; //DRIVER_DIR DRIVER_OE对应引脚
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;//普通输出模式
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;//推挽输出
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;//100M
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;//上拉
	GPIO_Init(GPIOE, &GPIO_InitStructure);//初始化GPIOE5,6
	
	GPIO_SetBits(GPIOE,GPIO_Pin_15);//PE5输出高 顺时针方向  DRIVER_DIR
}


void TIM1_OPM_RCR_Init2(u16 arr,u16 psc)
{		 					 
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
	TIM_OCInitTypeDef  TIM_OCInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1,ENABLE);  	//TIM1时钟使能    
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE); 	//使能PORTA时钟	                                                                     	

	GPIO_PinAFConfig(GPIOE,GPIO_PinSource14,GPIO_AF_TIM1); //GPIOE14复用为定时器1
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14;           //GPIOE14
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;        //复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;	//速度100MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;      //推挽复用输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;      //下拉
	GPIO_Init(GPIOE,&GPIO_InitStructure);               //初始化PE14
	
	TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
	
	TIM_TimeBaseStructure.TIM_Period = arr; //设置在下一个更新事件装入活动的自动重装载寄存器周期的值	 
	TIM_TimeBaseStructure.TIM_Prescaler =psc; //设置用来作为TIMx时钟频率除数的预分频值   
	TIM_TimeBaseStructure.TIM_ClockDivision = 0; //设置时钟分割:TDTS = Tck_tim
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; //TIM向上计数模式
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure); //根据TIM_TimeBaseInitStruct中指定的参数初始化TIMx的时间基数单位
	TIM_ClearITPendingBit(TIM1,TIM_IT_Update);

	TIM_UpdateRequestConfig(TIM1,TIM_UpdateSource_Regular); /********* 设置只有计数溢出作为更新中断 ********/
	TIM_SelectOnePulseMode(TIM1,TIM_OPMode_Single);/******* 单脉冲模式 **********/
 
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM2; //选择定时器模式:TIM脉冲宽度调制模式2
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; //比较输出2使能
	TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable; /****** 比较输出2N失能 *******/
	TIM_OCInitStructure.TIM_Pulse = arr>>1; //设置待装入捕获比较寄存器的脉冲值
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High; //输出极性:TIM输出比较极性高
	TIM_OC4Init(TIM1, &TIM_OCInitStructure);  //根据TIM_OCInitStruct中指定的参数初始化外设TIMx

	TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Enable);  //CH1预装载使能	 
	TIM_ARRPreloadConfig(TIM1, ENABLE); //使能TIMx在ARR上的预装载寄存器
	
	TIM_ITConfig(TIM1, TIM_IT_Update ,ENABLE);  //TIM1   使能或者失能指定的TIM中断
 
	NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_TIM10_IRQn;  //TIM1中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;  //先占优先级1级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;  //从优先级2级
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; //IRQ通道被使能
	NVIC_Init(&NVIC_InitStructure);  //根据NVIC_InitStruct中指定的参数初始化外设NVIC寄存器
	
	TIM_ClearITPendingBit(TIM1, TIM_IT_Update);  //清除TIMx的中断待处理位:TIM 中断源
	TIM_Cmd(TIM1, ENABLE);  //使能TIM1											  
}

//
//这里
void TIM1_UP_TIM10_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM1,TIM_FLAG_Update)!=RESET)//更新中断
	{
		TIM_ClearITPendingBit(TIM1,TIM_FLAG_Update);//清除更新中断标志位		
		if(is_rcr_finish2==0)//重复计数器未设置完成
		{
			if(rcr_integer2!=0) //整数部分脉冲还未发送完成
			{
				TIM1->RCR=RCR_VAL2;                 //设置重复计数值
				rcr_integer2--;                     //减少RCR_VAL+1个脉冲				
			}else if(rcr_remainder2!=0)           //余数部分脉冲 不位0
			{
				TIM1->RCR=rcr_remainder2-1;          //设置余数部分
				rcr_remainder2=0;                    //清零
				is_rcr_finish2=1;                    //重复计数器设置完成				
			}else goto out1;   //rcr_remainder=0，直接退出			 
			TIM_GenerateEvent(TIM1,TIM_EventSource_Update);  //产生一个更新事件 重新初始化计数器
			TIM_CtrlPWMOutputs(TIM1,ENABLE);	//MOE 主输出使能	
			TIM_Cmd(TIM1, ENABLE);  //使能TIM1			
			if(motor_dir2==CW2) //如果方向为顺时针   
				current_pos2+=(TIM1->RCR+1);//加上重复计数值
			else    //否则方向为逆时针
				current_pos2-=(TIM1->RCR+1);//减去重复计数值			
		}else
		{
out1:		is_rcr_finish2=1;//重复计数器设置完成
			TIM_CtrlPWMOutputs(TIM1,DISABLE);	//MOE 主输出关闭
			TIM_Cmd(TIM1, DISABLE);  //关闭TIM1				
		}	
	}
}


void TIM1_Startup2(u32 frequency)   //启动定时器8
{
	u16 temp_arr=1000000/frequency-1; 
	TIM_SetAutoreload(TIM1,temp_arr);//设定自动重装值	
	TIM_SetCompare1(TIM1,temp_arr>>1); //匹配值2等于重装值一半，是以占空比为50%	
	TIM_SetCounter(TIM1,0);//计数器清零
	TIM_Cmd(TIM1, ENABLE);  //使能TIM1
}



void Locate_Rle_X(long num,u32 frequency,DIR_Type2 dir) //相对定位函数
{
	if(num<=0) //数值小等于0 则直接返回
	{
		printf("\r\nThe num should be greater than zero!!\r\n");
		return;
	}
	if(TIM1->CR1&0x01)//上一次脉冲还未发送完成  直接返回
	{
		printf("\r\nThe last time pulses is not send finished,wait please!\r\n");
		return;
	}
	if((frequency<20)||(frequency>100000))//脉冲频率不在范围内 直接返回
	{
		printf("\r\nThe frequency is out of range! please reset it!!(range:20Hz~100KHz)\r\n");
		return;
	}
	motor_dir2=dir;//得到方向	
	DRIVER_DIR2=motor_dir2;//设置方向
	
	if(motor_dir2==CW2)//顺时针
		target_pos2=current_pos2+num;//目标位置
	else if(motor_dir2==CCW2)//逆时针
		target_pos2=current_pos2-num;//目标位置
	
	rcr_integer2=num/(RCR_VAL2+1);//重复计数整数部分
	rcr_remainder2=num%(RCR_VAL2+1);//重复计数余数部分
	is_rcr_finish2=0;//重复计数器未设置完成
	TIM1_Startup2(frequency);//开启TIM8
}


void Locate_Abs_X(long num,u32 frequency)//绝对定位函数
{
	if(TIM1->CR1&0x01)//上一次脉冲还未发送完成 直接返回
	{
		printf("\r\nThe last time pulses is not send finished,wait please!\r\n");
		return;
	}
	if((frequency<20)||(frequency>100000))//脉冲频率不在范围内 直接返回
	{
		printf("\r\nThe frequency is out of range! please reset it!!(range:20Hz~100KHz)\r\n");
		return;
	}
	target_pos2=num;//设置目标位置
	if(target_pos2!=current_pos2)//目标和当前位置不同
	{
		if(target_pos2>current_pos2)
			motor_dir2=CW2;//顺时针
		else
			motor_dir2=CCW2;//逆时针
		DRIVER_DIR2=motor_dir2;//设置方向
		
		rcr_integer2=abs(target_pos2-current_pos2)/(RCR_VAL2+1);//重复计数整数部分
		rcr_remainder2=abs(target_pos2-current_pos2)%(RCR_VAL2+1);//重复计数余数部分
		is_rcr_finish2=0;//重复计数器未设置完成
		TIM1_Startup2(frequency);//开启TIM8
	}
}


