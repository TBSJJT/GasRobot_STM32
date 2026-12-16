/*
 * 文件：sys.h
 * 作用：定义 GPIO 位带操作、四驱橡胶轮底盘全局运行状态，并汇总模块接口。
 */

#ifndef __SYS_H
#define __SYS_H

#include "stm32f4xx.h"
#include <math.h>
#include <stdio.h>

#define SYSTEM_SUPPORT_OS 0

/* Cortex-M4 外设位带地址换算 */
#define BITBAND(addr, bitnum)                                                                  \
    ((addr & 0xF0000000) + 0x02000000 + ((addr & 0x000FFFFF) << 5) + (bitnum << 2))
#define MEM_ADDR(addr) *((volatile unsigned long *)(addr))
#define BIT_ADDR(addr, bitnum) MEM_ADDR(BITBAND(addr, bitnum))

/* GPIO 输出/输入数据寄存器地址 */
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

/* 单个 GPIO 位读写（n = 0..15） */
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

/* 四轮累计编码器计数与 PI 控制增益 */
extern volatile long int Encoder_Left_Front;
extern volatile long int Encoder_Left_Back;
extern volatile long int Encoder_Right_Front;
extern volatile long int Encoder_Right_Back;
extern u32 calib_sample_count;
extern float Velocity_KP, Velocity_KI;

/* 控制源模式（1=ROS2 协议 v2，0=蓝牙 USART1 遥控）与蓝牙参数 */
extern volatile u8 mode_choose;
extern volatile u8 Bluetooth_Speed_Level;
extern float Yaw_Kp, Yaw_Kd, Yaw_set;

/* IMU 物理量与 Mahony 姿态角输出 */
extern float Gyro_x, Gyro_y, Gyro_z;
extern float Acc_x, Acc_y, Acc_z;
extern float Pitch, Yaw, Roll;

/* OLED 状态显示、WS2812 灯效状态与任务节拍 */
extern volatile u8 active_cmd_mode; /* ROS_CMD_MODE_TWIST / ROS_CMD_MODE_WHEEL */
extern short display_vx_mmps;
extern short display_wz_mradps;
extern int time_show_main;
extern volatile u8 task_flag_10ms, task_flag_100ms;
extern volatile u32 system_time_ms;
extern volatile u32 imu_timing_fault_count;
extern u8 ws2812_enabled, ws2812_color, ws2812_mode;

/* 模块头文件（保留蓝牙、WS2812 及底层 SPI/IIC/filter 驱动库） */
#include "delay.h"
#include "led.h"
#include "key.h"
#include "beep.h"
#include "oled.h"
#include "adc.h"
#include "watchdog.h"
#include "timer7.h"
#include "enc.h"
#include "motor.h"
#include "spi.h"
#include "ioi2c.h"
#include "filter.h"
#include "icm20602.h"
#include "imu.h"
#include "imu_bias_kalman.h"
#include "usart1_bluetooth.h"
#include "usart3.h"
#include "WS2812.h"
#include "control.h"

/* ARMCC 汇编辅助函数 */
void WFI_SET(void);
void INTX_DISABLE(void);
void INTX_ENABLE(void);
void MSR_MSP(u32 addr);

#endif
