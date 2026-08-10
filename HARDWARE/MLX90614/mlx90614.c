#include "mlx90614.h"

//SCL->PB10    SDA->PB11
float value = 0;

//初始化SMBUS
void SMBUS_Init(void)
{			
  GPIO_InitTypeDef  GPIO_InitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);//使能GPIOB时钟

  //GPIOB10,B11初始化设置
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;//普通输出模式
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;//推挽输出
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;//100MHz
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;//上拉
  GPIO_Init(GPIOB, &GPIO_InitStructure);//初始化
	SMBUS_SCL=1;
	SMBUS_SDA=1;
}

//开始信号
void SMBUS_Start(void)
{
	SDA_OUT();     //sda线输出
	SMBUS_SDA=1;
	delay_us(5);
	SMBUS_SCL=1;
	delay_us(5);
 	SMBUS_SDA=0;
	delay_us(5);
	//在SCK=1时，检测到SDA由1到0表示通信开始（下降沿）
	SMBUS_SCL=0;
	delay_us(5);
}	  

//结束信号
void SMBus_Stop(void)
{
	SMBUS_SCL=0;   // 拉低时钟线
	delay_us(5);	 // 延时几微妙
	SMBUS_SDA=0;   // 拉低数据线
	delay_us(5);	 // 延时几微妙
	SMBUS_SCL=1;   // 拉高时钟线
	delay_us(5);	 // 延时几微妙
	SMBUS_SDA=1;    // 拉高数据线
}

//不响应
void SMBUS_Ack(void)
{
	SMBUS_SCL=0;
	SDA_OUT();
	SMBUS_SDA=1;
	delay_us(2);
	SMBUS_SCL=1;
	delay_us(2);
	SMBUS_SCL=0;
}

//响应信号
void SMBUS_NAck(void)
{
	SMBUS_SCL=0;
	SDA_OUT();
	SMBUS_SDA=1;
	delay_us(2);
	SMBUS_SCL=1;
	delay_us(2);
	SMBUS_SCL=0;
}

//传输一个字节
void SMBus_Send_Byte(u8 txd)
{
	u8 t;   
	SDA_OUT(); 	    
	SMBUS_SCL=0;//拉低时钟开始数据传输
	for(t=0;t<8;t++)
	{              
		SMBUS_SDA=(txd&0x80)>>7;
		txd<<=1; 	  
		delay_us(2);   //对TEA5767这三个延时都是必须的
		SMBUS_SCL=1;
		delay_us(2); 
		SMBUS_SCL=0;	
		delay_us(2);
		SMBUS_SDA=0;
	}	
	//等待响应
	delay_us(2);
	SMBUS_SCL=1;
	delay_us(2); 
	SMBUS_SCL=0;
	delay_us(5);
}

//读一个字节
u8 SMBus_Read_Byte(u8 ack)
{
	u8 receive=0,i;
	SDA_IN();
	for(i=0;i<8;i++ )
	{
    SMBUS_SCL=0; 
    delay_us(2);
		SMBUS_SCL=1;
    receive<<=1;
    if(READ_SDA)receive++;   
		delay_us(1); 
	}	
	if(!ack)SMBUS_NAck();
	else SMBUS_Ack();
	return receive;
}

float SMBus_ReadData(void)
{
	u8 data_L=0,data_H=0;
	float data = 0 ;
	SMBUS_Start();
	SMBus_Send_Byte(0X00);
	SMBus_Send_Byte(0X07);
	SMBUS_Start();
	SMBus_Send_Byte(0X01);
	data_L=SMBus_Read_Byte(ACK);				//高8位数据
	data_H=SMBus_Read_Byte(ACK);				//低8位数据
	SMBus_Read_Byte(NACK);
	SMBus_Stop();
	data=((data_H<<8)+data_L)*0.02-273.15;
	return data;
}


int data_recive1(void)
{
	float temp=0;
	int a;
	temp = SMBus_ReadData();//筛选正常的数据
	if(temp>50) temp = value;
	else value = temp;
	a = temp*100;
	return a;
}

int data_recive2(void)
{
	float temp=0;
	int	i;
	for(i=0;i<10;i++)temp=temp+data_recive1();
	return (int)(temp/10);
}

