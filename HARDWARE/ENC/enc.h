/* 四路编码器初始化与增量读取接口。 */
#ifndef __ENC_H
#define __ENC_H
#include "sys.h"

#define ENCODER_TIM_PERIOD (u16)(65535) // 不可大于65535 因为F103的定时器是16位的。
int Read_Encoder(u8 TIMX);
void TIM5_IRQHandler(void);
void Encoder_Init_TIM5(void);
void TIM4_IRQHandler(void);
void Encoder_Init_TIM4(void);
void TIM3_IRQHandler(void);
void Encoder_Init_TIM3(void);
void TIM2_IRQHandler(void);
void Encoder_Init_TIM2(void);
// void TIM8_IRQHandler(void);
// void Encoder_Init_TIM8(void);
#endif
