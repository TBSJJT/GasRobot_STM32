#include "delay.h"
#include "sys.h"
#include "my_gy25.h"
#include "usart.h"
#include "delay.h"
/////////////////////////////////////////////////////////////////////////////////	 
//本程序WCY自己编写，未经允许，不得擅自使用
//GY25指令集


void gy25z_init(u8 usart)
{
     uart3_init(115200);
	   //usart_sent_instruction(usart);
}

void usart_sent_bytes(u8 usart,u8 *data,u8 bytes_length)
{
	u8 i;
	for(i=0;i<bytes_length;i++)
	{
		if(usart==1)
		{
			USART_SendData(USART1,data[i]);
		  while(USART_GetFlagStatus(USART1,USART_FLAG_TC)==RESET);
		}
		else if(usart==2)
		{
			USART_SendData(USART2,data[i]);
			while(USART_GetFlagStatus(USART2,USART_FLAG_TC)==RESET);
		}
		else if(usart==3)
		{
			USART_SendData(USART3,data[i]);
			while(USART_GetFlagStatus(USART3,USART_FLAG_TC)==RESET);
		}
	}
}

void usart_sent_instruction(u8 usart)
{
	
	//uint8_t send_data[2]={0};
	
  delay_ms(10);//延时不能删掉，删掉则第一条命令不能成功发送   玄学问题
	
	//查询模式，直接返回角度值------- 0xa5+0x51           
//	send_data[0]=0xa5;
//	send_data[1]=0x51;
	
//	usart_sent_bytes(usart,send_data,2);//发送欧拉角输出指令
//	delay_ms(100);           

	//校准------- 0xA5+0x54
//	send_data[0]=0xa5;
//	send_data[1]=0x54;
//	
//	usart_sent_bytes(usart,send_data,2);//发送欧拉角输出指令
//	delay_ms(100); 
////	
////	
////	
////	
//	
//	//校准------- 0xA5+0x55
//	send_data[0]=0xa5;
//	send_data[1]=0x55;
//	
//	usart_sent_bytes(usart,send_data,2);//发送欧拉角输出指令
//	delay_ms(100); 
//	
	
	
	
	
	
	
	
//	//输出数据设置指令------- 0xA5+0x52
//	send_data[0]=0xa5;
//	send_data[1]=0x52;
//	
//	usart_sent_bytes(usart,send_data,2);//发送欧拉角输出指令
//	delay_ms(100); 
//	
	
	
	
	
	
	
	
//	//输出数据设置指令------- 0xA5+0x54
//	send_data[0]=0xa5;
//	send_data[1]=0x54;
//	
//	usart_sent_bytes(usart,send_data,2);//发送欧拉角输出指令
//	delay_ms(100); 
//	
//	//输出数据设置指令------- 0xA5+0x55
//	send_data[0]=0xa5;
//	send_data[1]=0x55;
//	
//	usart_sent_bytes(usart,send_data,2);//发送欧拉角输出指令
//	delay_ms(100); 
//	
//	
}
//输出模式
//1.0xA5+0x51:查询模式，直接返回角度值
//2.0xA5+0x52:自动模式（角度）
//3.0xA5+0x53:自动模式（ASCII）
//4.0xA5+0x54:校正模式（横滚角）
//5.0xA5+0x55:校正模式（航向角）


//RX_BUF 接收缓冲区   GY25Z_State GY25Z状态
uint8_t RX_BUF[8]={0},GY25Z_Stata=0;	   
int16_t YAW=0,PITCH=0,ROLL=0;
int16_t final_YAW=0,final_PITCH=0,final_ROLL=0;
void USART3_IRQHandler(void)
{
	static uint8_t i=0;  //buff[25]={0};
	if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)	//判断是否接收到数据
	{
		RX_BUF[i++]=USART_ReceiveData(USART3);
	                      
		if(RX_BUF[0]!=0xaa)									//判断帧头
		{
			i=0;
			RX_BUF[0]=0;;
		}
	 
		if(i==8)												//当i计数值=5时，功能字节接受完毕，数据长度字节接收完毕
		{
			if(RX_BUF[7]==0x55)								//一帧数据接收完  i等于总数据个数
			{
				YAW=(RX_BUF[1]<<8|RX_BUF[2]);
				PITCH=(RX_BUF[3]<<8|RX_BUF[4]);
				ROLL=(RX_BUF[5]<<8|RX_BUF[6]);
				//gy25z_calulate();
				GY25Z_Stata=1;
			}
			i=0;
		}
		
		
		USART_ClearFlag(USART3,USART_FLAG_RXNE);			//清中断标志
	}	
}

TYPEDEF_GY25Z gy25z;

void gy25z_calulate()
{
		if(YAW>=180) final_YAW=YAW-655;
		else final_YAW=YAW;
		if(YAW>=180) final_PITCH=PITCH-475;
		else final_PITCH=180-PITCH;
}
