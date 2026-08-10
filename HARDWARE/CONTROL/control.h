/* 底盘控制参数、运动学结构和控制任务接口。 */
#ifndef __CONTROL_H
#define __CONTROL_H
#include "sys.h"

#define PI 3.14159265
/*
 * 单位约定
 * 线速度：m/s
 * 角速度：rad/s
 * 长度：m
 * 编码器目标：count / control_period
 */

/* 电机速度控制周期：5 ms */
#define MOTOR_CONTROL_PERIOD_S 0.005f

/*
 * 实测编码器换算：
 * 小车行驶 2 m，编码器累计约 12417 count。
 * 更换轮子、电机、减速比或编码器后，需要重新测量。
 */
/* TI12 quadrature mode doubles the count rate measured in the old TI1 mode. */
#define ENCODER_COUNTS_PER_METER (12417.0f / 2.0f)

/*
 * m/s 转换成“每个控制周期内的编码器计数”。
 * count/period = m/s × count/m × s/period
 */
#define MPS_TO_ENCODER_PER_PERIOD (ENCODER_COUNTS_PER_METER * MOTOR_CONTROL_PERIOD_S)

/* TIM8 ARR is 7199. Keep margin below 100% duty for current regulation. */
#define MOTOR_PWM_LIMIT 6500

// 平滑处理后的三轴速度
typedef struct
{
    float VX;
    float VY;
    float VZ;
} Smooth_Control;

// 电机速度控制相关参数结构体
typedef struct
{
    int Encoder; // Read the real time speed of the motor by encoder //编码器数值，读取电机实时速度
    float Motor_Pwm; // 当前 PWM 控制量
                     // //电机PWM数值，控制电机实时速度
    float Target; // Control the target speed of the motor //电机目标速度值，控制电机目标速度
    float Velocity_KP; // 速度环比例系数
    float Velocity_KI; // 速度环积分系数
} Motor_parameter;

extern int myabs(int a);
void Data_collection(void);
void IMU_Task_10ms(float dt_s);
int velocity(int encoder_speed);
void HMI_control(void);
int Incremental_PI(int Encoder, int Target);
int Incremental_PI6(int Encoder, int Target, int My_Velocity_Kp, int My_Velocity_Ki);
void Xianfu_Pwm(void);
void Xianfu_steer(void);
void steer_locate(void);
void bujin_locate(void);
void OPENMV_get_coordinate(void);
void Xianfu_threshold(void);
void Xianfu_threshold_decimal(void);
void Xianfu_adjust(void);
void Set_Pwm(int motor_a, int motor_b, int motor_c, int motor_d);
void Bluetooth_Mec_transform(void);
void Bluetooth_Akm_transform(void);
int Incremental_PI_A(float Encoder, float Target);
int Incremental_PI_B(float Encoder, float Target);
int Incremental_PI_C(float Encoder, float Target);
int Incremental_PI_D(float Encoder, float Target);
void Get_Angle(void);
void Smooth_control(float vx, float vy, float vz);
void Drive_Motor(float Vx, float Vy, float Vz);
extern Smooth_Control smooth_control;
extern Motor_parameter MOTOR_A, MOTOR_B, MOTOR_C, MOTOR_D;
#endif
