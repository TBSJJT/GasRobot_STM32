/* USART1 蓝牙遥控接收接口。 */
#ifndef __USART1_BLUEBOOTH_H
#define __USART1_BLUEBOOTH_H
#include "sys.h"

#define USART_REC_LEN1 200 // 定义最大接收字节数 200
#define EN_USART1_RX 1     // 使能（1）/禁止（0）串口1接收

extern u8 USART_RX_BUF1[USART_REC_LEN1]; // 接收缓冲,最大USART_REC_LEN个字节.末字节为换行符
extern u16 USART_RX_STA1;                // 接收状态标记
extern volatile u8 Usart1_control_flag;
#define BT_RADIUS_MIN_MM 300U
#define BT_RADIUS_DEFAULT_MM 450U
#define BT_RADIUS_MAX_MM 800U
#define BT_RADIUS_STEP_MM 50U
extern volatile u16 Bluetooth_Radius_Mm;
extern u8 Usart1_Receive;
void uart1_init(u32 bound);
void USART1_IRQHandler(void);
#endif
