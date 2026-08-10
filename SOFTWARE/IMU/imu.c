/*
 * 文件：imu.c
 * 作用：使用 Mahony 重力反馈和四元数积分计算 Roll、Pitch、Yaw。
 * 限制：六轴 IMU 没有绝对航向观测，Yaw 仍需依靠零偏抑制或外部参考。
 */

#include "imu.h"
#include <math.h>

#define IMU_VECTOR_EPSILON 1.0e-12f
#define IMU_RAD_TO_DEG 57.2957795f
#define IMU_MIN_PERIOD_S 0.002f
#define IMU_MAX_PERIOD_S 0.050f
#define IMU_MIN_GRAVITY_G 0.85f
#define IMU_MAX_GRAVITY_G 1.15f
#define IMU_INTEGRAL_LIMIT_RADPS 0.05f

/* 经过零偏校正后的传感器数据，角速度单位为 °/s，加速度单位为 g。 */
float Gyro_x = 0.0f;
float Gyro_y = 0.0f;
float Gyro_z = 0.0f;
float Acc_x = 0.0f;
float Acc_y = 0.0f;
float Acc_z = 0.0f;

/* 输出欧拉角，单位为度。 */
float Pitch = 0.0f;
float Yaw = 0.0f;
float Roll = 0.0f;

/* Mahony 比例和积分增益；加速度反馈主要约束 Roll 与 Pitch。 */
float IMU_Kp = 0.5f;
float IMU_Ki = 0.0005f;
float exInteg = 0.0f;
float eyInteg = 0.0f;
float ezInteg = 0.0f;

/* 单位四元数，q0 为实部。 */
float q0 = 1.0f;
float q1 = 0.0f;
float q2 = 0.0f;
float q3 = 0.0f;

static float IMU_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
        return minimum;
    if (value > maximum)
        return maximum;
    return value;
}

/*
 * 更新一次姿态。
 * gx/gy/gz：rad/s；ax/ay/az：g；dt_s：本次采样间隔，单位 s。
 */
void IMUupdate(float gx, float gy, float gz, float ax, float ay, float az, float dt_s)
{
    float norm;
    float vx;
    float vy;
    float vz;
    float ex;
    float ey;
    float ez;
    float old_q0;
    float old_q1;
    float old_q2;
    float old_q3;
    float sin_pitch;

    dt_s = IMU_Clamp(dt_s, IMU_MIN_PERIOD_S, IMU_MAX_PERIOD_S);

    /*
     * 只有加速度模长接近 1 g 时才认为它主要来自重力。
     * 急加速或碰撞期间跳过重力校正，避免把运动加速度误当成倾角。
     */
    norm = sqrtf(ax * ax + ay * ay + az * az);
    if (norm >= IMU_MIN_GRAVITY_G && norm <= IMU_MAX_GRAVITY_G)
    {
        ax /= norm;
        ay /= norm;
        az /= norm;

        /* 由当前四元数计算机体系中的估计重力方向。 */
        vx = 2.0f * (q1 * q3 - q0 * q2);
        vy = 2.0f * (q0 * q1 + q2 * q3);
        vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        /* 测量重力与估计重力的叉积即为姿态误差。 */
        ex = ay * vz - az * vy;
        ey = az * vx - ax * vz;
        ez = ax * vy - ay * vx;

        /* 积分项补偿低频误差，并限幅防止长期饱和。 */
        exInteg += IMU_Ki * ex * dt_s;
        eyInteg += IMU_Ki * ey * dt_s;
        ezInteg += IMU_Ki * ez * dt_s;
        exInteg = IMU_Clamp(exInteg, -IMU_INTEGRAL_LIMIT_RADPS, IMU_INTEGRAL_LIMIT_RADPS);
        eyInteg = IMU_Clamp(eyInteg, -IMU_INTEGRAL_LIMIT_RADPS, IMU_INTEGRAL_LIMIT_RADPS);
        ezInteg = IMU_Clamp(ezInteg, -IMU_INTEGRAL_LIMIT_RADPS, IMU_INTEGRAL_LIMIT_RADPS);

        gx += IMU_Kp * ex + exInteg;
        gy += IMU_Kp * ey + eyInteg;
        gz += IMU_Kp * ez + ezInteg;
    }

    /* 保存旧值，保证四个新分量都从同一个时刻的四元数计算。 */
    old_q0 = q0;
    old_q1 = q1;
    old_q2 = q2;
    old_q3 = q3;

    q0 = old_q0 + (-old_q1 * gx - old_q2 * gy - old_q3 * gz) * (0.5f * dt_s);
    q1 = old_q1 + (old_q0 * gx + old_q2 * gz - old_q3 * gy) * (0.5f * dt_s);
    q2 = old_q2 + (old_q0 * gy - old_q1 * gz + old_q3 * gx) * (0.5f * dt_s);
    q3 = old_q3 + (old_q0 * gz + old_q1 * gy - old_q2 * gx) * (0.5f * dt_s);

    /* 四元数归一化；异常时恢复到单位姿态，避免 NaN 继续传播。 */
    norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (norm <= IMU_VECTOR_EPSILON)
    {
        q0 = 1.0f;
        q1 = 0.0f;
        q2 = 0.0f;
        q3 = 0.0f;
        exInteg = 0.0f;
        eyInteg = 0.0f;
        ezInteg = 0.0f;
        Pitch = 0.0f;
        Roll = 0.0f;
        Yaw = 0.0f;
        return;
    }

    q0 /= norm;
    q1 /= norm;
    q2 /= norm;
    q3 /= norm;

    /* 四元数转换为 Z-Y-X 欧拉角，atan2f 可保留正确象限。 */
    Roll =
        atan2f(2.0f * (q0 * q1 + q2 * q3), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3) * IMU_RAD_TO_DEG;

    sin_pitch = 2.0f * (q0 * q2 - q1 * q3);
    sin_pitch = IMU_Clamp(sin_pitch, -1.0f, 1.0f);
    Pitch = asinf(sin_pitch) * IMU_RAD_TO_DEG;

    Yaw =
        atan2f(2.0f * (q0 * q3 + q1 * q2), q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3) * IMU_RAD_TO_DEG;
}
