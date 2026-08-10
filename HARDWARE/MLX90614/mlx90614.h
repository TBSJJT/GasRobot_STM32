#ifndef __MLX_H
#define __MLX_H

#include "sys.h" 

//IO方向设置
#define SDA_IN()  {GPIOB->MODER&=~(3<<(11*2));GPIOB->MODER|=0<<(11*2);}	//PB9输入模式
#define SDA_OUT() {GPIOB->MODER&=~(3<<(11*2));GPIOB->MODER|=1<<(11*2);} //PB9输出模式
//IO操作函数	 
#define SMBUS_SCL    PBout(10) //SCL
#define SMBUS_SDA    PBout(11) //SDA	 
#define READ_SDA   PBin(11)  //输入SDA 

#define WRAddress 0x00
#define ReAddress 0x01
#define ACK 1
#define NACK 0




void SMBUS_Init(void);
void SMBUS_Start(void);
void SMBus_Stop(void);
void SMBUS_NAck(void);
void SMBUS_Ack(void);
void SMBus_Send_Byte(u8 txd);
u8 SMBus_Read_Byte(u8 ack);
float SMBus_ReadData(void);
int data_recive1(void);
int data_recive2(void);

#endif
