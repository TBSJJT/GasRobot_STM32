#ifndef __IMU_BIAS_KALMAN_H__
#define __IMU_BIAS_KALMAN_H__

#include "stm32f4xx.h"

/*
 * 六轴 IMU 运行时零偏估计器。
 * 只有底盘和 IMU 同时满足静止条件时才更新零偏；静止确认后执行
 * 零角速率更新（ZARU），防止残余噪声继续积分到 Yaw。
 */
void IMU_BiasKalman_Init(float bias_x_lsb, float bias_y_lsb, float bias_z_lsb, float temperature_c);

void IMU_BiasKalman_Update(int16_t acc_x_lsb, int16_t acc_y_lsb, int16_t acc_z_lsb,
                           int16_t gyro_x_lsb, int16_t gyro_y_lsb, int16_t gyro_z_lsb,
                           float temperature_c, float dt_s, uint8_t chassis_stationary_hint,
                           float *gyro_x_dps, float *gyro_y_dps, float *gyro_z_dps);

/* 诊断接口：返回当前温度下的零偏、Z 轴温度斜率和静止状态。 */
float IMU_BiasKalman_GetBiasX(void);
float IMU_BiasKalman_GetBiasY(void);
float IMU_BiasKalman_GetBiasZ(void);
float IMU_BiasKalman_GetZSlope(void);
uint8_t IMU_BiasKalman_IsStationary(void);
uint32_t IMU_BiasKalman_GetStationaryTimeMs(void);

#endif
