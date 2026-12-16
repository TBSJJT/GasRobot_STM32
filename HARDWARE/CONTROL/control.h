/* 四驱橡胶轮底盘控制参数、PI 状态结构与控制任务接口。 */
#ifndef __CONTROL_H
#define __CONTROL_H
#include "sys.h"

#define PI 3.14159265f

/* 电机速度闭环周期：5 ms (200 Hz) */
#define MOTOR_CONTROL_PERIOD_S 0.005f

/*
 * JGB37-520R30-12 电机 + 100 mm Mud Country 橡胶越野胎编码器参数：
 * 13 线双相霍尔 × 1:30 减速比 × TIM TI12 四倍频 = 1560 PPR
 * 几何半径 50 mm。2026-12-15 fwd02 两条 2 m 标线间往返三组，
 * 六趟有效半径中位数 49.1757 mm，取 49.18 mm。
 */
#define ENCODER_PPR 1560.0f
#define WHEEL_EFFECTIVE_RADIUS_M 0.04918f
#define ENCODER_COUNTS_PER_METER (ENCODER_PPR / (2.0f * PI * WHEEL_EFFECTIVE_RADIUS_M))
#define MPS_TO_ENCODER_PER_PERIOD (ENCODER_COUNTS_PER_METER * MOTOR_CONTROL_PERIOD_S)

/* TIM8 ARR = 7199，限幅预留裕量 */
#define MOTOR_PWM_LIMIT 6500

/* 1:30 减速箱低速静摩擦死区启动前馈占空比（范围 0 ~ 7199） */
#define MOTOR_DEADZONE_PWM 380.0f

typedef struct
{
    int Encoder;     /* 当前 5 ms 周期编码器增量计数 */
    float Motor_Pwm; /* 当前输出 PWM */
    float Target;    /* 目标速度（count / 5 ms，前进统一为正） */
} Motor_parameter;

extern Motor_parameter MOTOR_A, MOTOR_B, MOTOR_C, MOTOR_D;

int myabs(int a);
void Data_collection(void);
void IMU_Task_10ms(float dt_s);
void Set_Pwm(int motor_a, int motor_b, int motor_c, int motor_d);
void Drive_Wheel_Speeds(float v_left_mps, float v_right_mps);
void Drive_Twist(float vx_mps, float wz_radps);
void Bluetooth_Skid_Control(void);

#endif
