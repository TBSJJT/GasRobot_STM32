/* 文件：timer7.c；作用：配置 1 ms 系统控制节拍定时器。 */

#include "timer7.h"

void TIM7_Int_Init(u16 arr, u16 psc)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE); /// 使能TIM7时钟

    TIM_TimeBaseInitStructure.TIM_Period = arr;                     // 自动重装载值
    TIM_TimeBaseInitStructure.TIM_Prescaler = psc;                  // 定时器分频
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up; // 向上计数模式
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;

    TIM_TimeBaseInit(TIM7, &TIM_TimeBaseInitStructure); // 初始化TIM7

    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE); // 允许定时器7更新中断
    TIM_Cmd(TIM7, ENABLE);                     // 使能定时7

    NVIC_InitStructure.NVIC_IRQChannel = TIM7_IRQn;              // 定时器7中断
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x00; // 抢占优先级0
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x00;        // 子优先级0
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}
