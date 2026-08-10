#ifndef GY25_H
#define GY25_H
#include "sys.h"

typedef struct
{
	double Yaw;
	double Pitch;
	double Roll;
	double T;
	double Gyro_x;
	double Gyro_y;
  double Gyro_z;
	double Acc_x;
	double Acc_y;
	double Acc_z;
}TYPEDEF_GY25Z;
extern int16_t YAW,PITCH,ROLL;	
extern TYPEDEF_GY25Z gy25z;	
extern uint8_t RX_BUF[8],GY25Z_Stata;	
void gy25z_init(u8 usart);     //usart 串口号
void usart_sent_bytes(u8 usart,u8 *data,u8 bytes_length); //串口发送一组字节
void usart_sent_instruction(u8 usart);             //串口发送命令
void gy25z_calulate(void);



#endif

