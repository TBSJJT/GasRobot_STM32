/* UART4 NRF/调试通信接口。 */
#ifndef __UART4_NRF_H
#define __UART4_NRF_H
#include "sys.h"
#define UART_REC_LEN4 200 // 定义最大接收字节数 200
#define EN_UART4_RX 1     // 使能（1）/禁止（0）串口1接收

extern u8 UART_RX_BUF4[UART_REC_LEN4]; // 接收缓冲,最大USART_REC_LEN个字节.末字节为换行符
extern u16 UART_RX_STA4;               // 接收状态标记

void uart4_NRF_init(u32 bound);
void UART4_IRQHandler(void);
void uart4_send(u8 data);

void vcan_sendware(u8 *wareaddr, int waresize);
void uart_putbuff(u8 *buff, int len);

#endif
