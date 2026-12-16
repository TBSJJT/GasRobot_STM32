/* TB6612 四驱橡胶轮滑移转向底盘：电机方向、PWM 与几何参数定义。 */
#ifndef __MOTOR_H
#define __MOTOR_H
#include "sys.h"

#define PWMA TIM8->CCR1 // PC6 (LF)
#define PWMB TIM8->CCR2 // PC7 (RF)
#define PWMC TIM8->CCR3 // PC8 (LB)
#define PWMD TIM8->CCR4 // PC9 (RB)

#define AIN2 PCout(0)
#define AIN1 PCout(1)
#define BIN2 PCout(2)
#define BIN1 PCout(3)
#define CIN2 PEout(0)
#define CIN1 PEout(1)
#define DIN2 PEout(2)
#define DIN1 PEout(3)

/*
 * 2026-12-15 室内实车（两层，整车 2.4 kg），轮心到轮心。
 * 半轮距 b = B/2，半轴距 a = L/2。χ 为 spin01 双向原地旋转
 * 编码器与 IMU 航向差估计的中位数，待顶置相机与圆弧试验复核。
 * 保留物理轮距，等效轮距只在 SKID_EFF_HALF_TRACK_M 中补偿一次。
 */
#define SKID_HALF_TRACK_M 0.125f      /* B = 250 mm */
#define SKID_HALF_WHEELBASE_M 0.1025f /* L = 205 mm */
#define SKID_STEER_CHI 1.612f
#define SKID_EFF_HALF_TRACK_M (SKID_HALF_TRACK_M * SKID_STEER_CHI)

void TB6612FNG_Motor_Init(void);
void TB6612FNG_PWM_Init(u32 arr, u32 psc);
void Motor_EmergencyStop(void);

#endif
