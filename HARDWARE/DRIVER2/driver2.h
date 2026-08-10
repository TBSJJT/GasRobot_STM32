#ifndef __DRIVER2_H
#define __DRIVER2_H
#include "sys.h"
#include "stdlib.h"	

//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//此例程有参考论坛网友例程的一部分(http://www.openedv.com/thread-41832-1-1.html)
//ALIENTEK STM32F407开发板
//步进电机驱动器 测试代码			   
//lycreturn@ALIENTEK
//技术论坛:www.openedv.com
//修改日期:2016/05/12
//版本：V1.0
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2009-2019
//All rights reserved	
//********************************************************************************
//修改日期:2016/05/12
//////////////////////////////////////////////////////////////////////////////////

#define DRIVER_DIR2   PEout(15) // 旋转方向
#define RCR_VAL2    255  //每计数（RCR_VAL+1）次，中断一次，这个值（0~255）设置大一些可以降低中断频率

typedef enum
{
	CW2 = 1,//高电平顺时针
	CCW2 = 0,//低电平逆时针
}DIR_Type2;//运行方向

extern long target_pos2;//有符号方向
extern long current_pos2;//有符号方向

void Driver_Init2(void);//驱动器初始化
void TIM1_OPM_RCR_Init2(u16 arr,u16 psc);//TIM8_CH2 单脉冲输出+重复计数功能初始化
void TIM1_Startup2(u32 frequency);   //启动定时器8
void Locate_Rle_X(long num,u32 frequency,DIR_Type2 dir); //相对定位函数
void Locate_Abs_X(long num,u32 frequency);//绝对定位函数
#endif


