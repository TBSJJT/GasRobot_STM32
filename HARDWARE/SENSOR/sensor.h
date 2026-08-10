#ifndef __SENSOR_H
#define __SENSOR_H
#include "sys.h"


/*下面的方式是通过直接操作库函数方式读取IO*/
#define INFRARE0 		GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_7) //PA7
#define SHAKE0 		  GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_8)	//PA8

void SENSOR_Init(void);//初始化		 
#endif
