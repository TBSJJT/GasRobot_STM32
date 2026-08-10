/* TB6612 电机方向、PWM 和紧急停机接口。 */
#ifndef __MOTOR_H
#define __MOTOR_H
#include "sys.h"

#define PWMA TIM8->CCR1 // PC6
#define PWMB TIM8->CCR2 // PC7
#define PWMC TIM8->CCR3 // PC8
#define PWMD TIM8->CCR4 // PC9

#define AIN2 PCout(0)
#define AIN1 PCout(1)
#define BIN2 PCout(2)
#define BIN1 PCout(3)
#define CIN2 PEout(0)
#define CIN1 PEout(1)
#define DIN2 PEout(2)
#define DIN1 PEout(3)

// 轮距 麦轮是一半
#define MEC_wheelspacing 0.133
// 轴距 麦轮是一半
#define MEC_axlespacing 0.103

void TB6612FNG_Motor_Init(void);
void TB6612FNG_PWM_Init(u32 arr, u32 psc);
void Motor_EmergencyStop(void);
#endif
