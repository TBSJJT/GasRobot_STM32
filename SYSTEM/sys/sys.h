/*
 * 文件：sys.h
 * 作用：定义 GPIO 位带操作、全局运行状态，并汇总当前工程使用的模块接口。
 */

#ifndef __SYS_H
#define __SYS_H

#include "stm32f4xx.h"
#include <math.h>

/* 当前工程未使用 uC/OS。 */
#define SYSTEM_SUPPORT_OS 0

/* Cortex-M4 外设位带地址换算。 */
#define BITBAND(addr, bitnum)                                                                  \
    ((addr & 0xF0000000) + 0x02000000 + ((addr & 0x000FFFFF) << 5) + (bitnum << 2))
#define MEM_ADDR(addr) *((volatile unsigned long *)(addr))
#define BIT_ADDR(addr, bitnum) MEM_ADDR(BITBAND(addr, bitnum))

/* GPIO 输出/输入数据寄存器地址。 */
#define GPIOA_ODR_Addr (GPIOA_BASE + 20)
#define GPIOB_ODR_Addr (GPIOB_BASE + 20)
#define GPIOC_ODR_Addr (GPIOC_BASE + 20)
#define GPIOD_ODR_Addr (GPIOD_BASE + 20)
#define GPIOE_ODR_Addr (GPIOE_BASE + 20)
#define GPIOF_ODR_Addr (GPIOF_BASE + 20)
#define GPIOG_ODR_Addr (GPIOG_BASE + 20)
#define GPIOH_ODR_Addr (GPIOH_BASE + 20)
#define GPIOI_ODR_Addr (GPIOI_BASE + 20)

#define GPIOA_IDR_Addr (GPIOA_BASE + 16)
#define GPIOB_IDR_Addr (GPIOB_BASE + 16)
#define GPIOC_IDR_Addr (GPIOC_BASE + 16)
#define GPIOD_IDR_Addr (GPIOD_BASE + 16)
#define GPIOE_IDR_Addr (GPIOE_BASE + 16)
#define GPIOF_IDR_Addr (GPIOF_BASE + 16)
#define GPIOG_IDR_Addr (GPIOG_BASE + 16)
#define GPIOH_IDR_Addr (GPIOH_BASE + 16)
#define GPIOI_IDR_Addr (GPIOI_BASE + 16)

/* 单个 GPIO 位读写。n 的有效范围为 0～15。 */
#define PAout(n) BIT_ADDR(GPIOA_ODR_Addr, n)
#define PAin(n) BIT_ADDR(GPIOA_IDR_Addr, n)
#define PBout(n) BIT_ADDR(GPIOB_ODR_Addr, n)
#define PBin(n) BIT_ADDR(GPIOB_IDR_Addr, n)
#define PCout(n) BIT_ADDR(GPIOC_ODR_Addr, n)
#define PCin(n) BIT_ADDR(GPIOC_IDR_Addr, n)
#define PDout(n) BIT_ADDR(GPIOD_ODR_Addr, n)
#define PDin(n) BIT_ADDR(GPIOD_IDR_Addr, n)
#define PEout(n) BIT_ADDR(GPIOE_ODR_Addr, n)
#define PEin(n) BIT_ADDR(GPIOE_IDR_Addr, n)
#define PFout(n) BIT_ADDR(GPIOF_ODR_Addr, n)
#define PFin(n) BIT_ADDR(GPIOF_IDR_Addr, n)
#define PGout(n) BIT_ADDR(GPIOG_ODR_Addr, n)
#define PGin(n) BIT_ADDR(GPIOG_IDR_Addr, n)
#define PHout(n) BIT_ADDR(GPIOH_ODR_Addr, n)
#define PHin(n) BIT_ADDR(GPIOH_IDR_Addr, n)
#define PIout(n) BIT_ADDR(GPIOI_ODR_Addr, n)
#define PIin(n) BIT_ADDR(GPIOI_IDR_Addr, n)

#define CONTROL_DELAY 500

/* 人机界面与通信状态。 */
extern u8 HMI_DATA_flag;
extern u8 Pass_flag;
extern u8 HMI_Res;
extern u8 Res_Flag;
extern u32 MCU_Res;
extern u8 key;
extern u8 rand_num;
extern u8 Usart_Receive_Show;

/* 底盘编码器、电机和控制参数。 */
extern volatile long int Encoder_Left_Front;
extern volatile long int Encoder_Left_Back;
extern volatile long int Encoder_Right_Front;
extern volatile long int Encoder_Right_Back;
extern int Motor_Left_Front, Motor_Right_Front, Motor_Left_Back, Motor_Right_Back;
extern int Left_Front_Dis, Left_Back_Dis, Right_Front_Dis, Right_Back_Dis;
extern float Velocity_KP, Velocity_KI;
extern float Vx, Vy, Vz;
extern volatile u8 Bluetooth_Speed_Level;
extern volatile u8 mode_choose, Movement_choose;
extern float Yaw_Kp, Yaw_Kd, Yaw_set;

/* IMU 输入、姿态输出和旧平衡控制变量。 */
extern float Gyro_x, Gyro_y, Gyro_z;
extern float Acc_x, Acc_y, Acc_z;
extern float Pitch, Yaw, Roll;
extern float Angle_Balance_X, Gyro_Balance, Gyro_Turn, Acceleration_Z;

/* ROS2 命令、显示和调度状态。 */
extern short Move_X, Move_Y, Move_Z, Move_X_Show, Move_Y_Show, Move_Z_Show;
extern float DataBuf_float[2];
extern short DataBuf_short[1];
extern int time_show_control, time_show_main;
extern volatile u8 task_flag_10ms, task_flag_20ms, task_flag_100ms;
extern volatile u32 system_time_ms;
extern volatile u32 imu_timing_fault_count;
extern u8 ws2812_color, ws2812_mode;

/* 当前 Keil 目标使用的应用模块。 */
#include "led.h"
#include "key.h"
#include "usart3.h"
#include "beep.h"
#include "oled.h"
#include "timer7.h"
#include "USART_HMI.h"
#include "control.h"
#include "delay.h"
#include "spi.h"
#include "usart1_bluetooth.h"
#include "uart4_NRF.h"
#include "DataScope_DP.h"
#include "enc.h"
#include "motor.h"
#include "ioi2c.h"
#include "filter.h"
#include "icm20602.h"
#include "imu.h"
#include "imu_bias_kalman.h"
#include "WS2812.h"
#include "adc.h"
#include "watchdog.h"

/* ARMCC 汇编辅助函数。 */
void WFI_SET(void);
void INTX_DISABLE(void);
void INTX_ENABLE(void);
void MSR_MSP(u32 addr);

#endif
