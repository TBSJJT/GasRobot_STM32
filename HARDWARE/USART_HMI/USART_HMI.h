/* 串口触摸屏指令封装接口。 */
#ifndef __USART_HMI_H
#define __USART_HMI_H
#include "stdio.h"
#include "stm32f4xx_conf.h"
#include "sys.h"

#define USART_REC_LEN2 8 // 定义串口屏接收字节数
#define EN_USART2_RX 1   // 使能（1）/禁止（0）串口2接收

extern u8 USART_RX_BUF2[USART_REC_LEN2]; // 接收缓冲,最大USART_REC_LEN个字节
extern u16 USART_RX_STA2;                // 接收状态标记
extern u8 RX_BUF2[8];

void uart2_init(u32 bound);
void HMISends(char *buf1);
void HMISendb(u8 k);
void HMISend_num(u32 k);
void HMI_Cell_Con(char *Cell, char *Fac, u32 Number);
void HMI_Curve(u8 Obj, u8 CH, u8 Val);
void HMI_Music(u8 Obj, u8 CH, u8 Val);
#endif
