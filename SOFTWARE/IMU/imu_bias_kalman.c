/*
 * 文件：imu_bias_kalman.c
 * 作用：检测底盘静止状态，在线估计陀螺仪零偏与温度斜率，并执行 ZARU。
 */

#include "imu_bias_kalman.h"
#include <math.h>

/* 当前 ICM20602 量程：加速度 ±8 g，陀螺仪 ±250°/s。 */
#define ACC_LSB_PER_G 4096.0f
#define GYRO_LSB_PER_DPS 131.0f

/* 静止检测阈值；同时还必须满足底盘编码器静止条件。 */
#define STATIONARY_ACC_TOLERANCE_G 0.06f
#define STATIONARY_GYRO_LIMIT_DPS 1.0f
#define STATIONARY_CONFIRM_TIME_S 1.0f

/* 二状态温漂模型：bias(T) = 参考温度零偏 + 温度斜率 × 温差。 */
#define KALMAN_GYRO_MEASUREMENT_R_LSB2 64.0f
#define KALMAN_BIAS_PROCESS_Q_LSB2_PER_S 0.02f
#define KALMAN_SLOPE_PROCESS_Q_PER_S 0.00002f
#define KALMAN_MAX_TEMP_DELTA_C 35.0f
#define KALMAN_MAX_SLOPE_LSB_PER_C 10.0f

typedef struct
{
    float bias_at_reference; /* 参考温度下的零偏，单位 LSB。 */
    float slope;             /* 零偏温度斜率，单位 LSB/°C。 */
    float p00;               /* 零偏估计方差。 */
    float p01;               /* 零偏与温度斜率的协方差。 */
    float p11;               /* 温度斜率估计方差。 */
} BiasKalmanAxis;

static BiasKalmanAxis bias_x;
static BiasKalmanAxis bias_y;
static BiasKalmanAxis bias_z;
static float reference_temperature_c;
static float current_temperature_delta_c;
static float stationary_time_s;
static uint8_t stationary;

static float clamp_float(float value, float minimum, float maximum)
{
    if (value < minimum)
        return minimum;
    if (value > maximum)
        return maximum;
    return value;
}

static void bias_axis_init(BiasKalmanAxis *axis, float initial_bias)
{
    axis->bias_at_reference = initial_bias;
    axis->slope = 0.0f;
    axis->p00 = 4.0f;
    axis->p01 = 0.0f;
    axis->p11 = 4.0f;
}

static float bias_axis_value(const BiasKalmanAxis *axis, float delta_temperature)
{
    return axis->bias_at_reference + axis->slope * delta_temperature;
}

static void bias_axis_predict(BiasKalmanAxis *axis, float dt_s)
{
    /* 随时间增加不确定度，使滤波器能跟踪缓慢变化的零偏。 */
    axis->p00 += KALMAN_BIAS_PROCESS_Q_LSB2_PER_S * dt_s;
    axis->p11 += KALMAN_SLOPE_PROCESS_Q_PER_S * dt_s;
}

static void bias_axis_measure(BiasKalmanAxis *axis, float raw_gyro_lsb, float delta_temperature)
{
    float innovation;
    float innovation_variance;
    float hp0;
    float hp1;
    float k0;
    float k1;
    float old_p00;
    float old_p01;
    float old_p11;
    float new_p01_a;
    float new_p01_b;

    /* H = [1, ΔT]，观测量为静止时的原始陀螺仪输出。 */
    old_p00 = axis->p00;
    old_p01 = axis->p01;
    old_p11 = axis->p11;

    hp0 = old_p00 + delta_temperature * old_p01;
    hp1 = old_p01 + delta_temperature * old_p11;
    innovation_variance = hp0 + delta_temperature * hp1 + KALMAN_GYRO_MEASUREMENT_R_LSB2;

    if (innovation_variance <= 0.0f)
        return;

    k0 = hp0 / innovation_variance;
    k1 = hp1 / innovation_variance;
    innovation = raw_gyro_lsb - bias_axis_value(axis, delta_temperature);

    /* 使用卡尔曼增益更新零偏和温度斜率。 */
    axis->bias_at_reference += k0 * innovation;
    axis->slope += k1 * innovation;
    axis->slope = clamp_float(axis->slope, -KALMAN_MAX_SLOPE_LSB_PER_C, KALMAN_MAX_SLOPE_LSB_PER_C);

    /* 更新协方差，并保持非对角元素对称。 */
    axis->p00 = old_p00 - k0 * hp0;
    new_p01_a = old_p01 - k0 * hp1;
    new_p01_b = old_p01 - k1 * hp0;
    axis->p01 = 0.5f * (new_p01_a + new_p01_b);
    axis->p11 = old_p11 - k1 * hp1;

    if (axis->p00 < 0.0001f)
        axis->p00 = 0.0001f;
    if (axis->p11 < 0.0001f)
        axis->p11 = 0.0001f;
}

void IMU_BiasKalman_Init(float bias_x_lsb, float bias_y_lsb, float bias_z_lsb, float temperature_c)
{
    /* 启动校准结果作为三个轴的初始零偏。 */
    bias_axis_init(&bias_x, bias_x_lsb);
    bias_axis_init(&bias_y, bias_y_lsb);
    bias_axis_init(&bias_z, bias_z_lsb);
    reference_temperature_c = temperature_c;
    current_temperature_delta_c = 0.0f;
    stationary_time_s = 0.0f;
    stationary = 0U;
}
/* imu 零偏卡尔曼滤波更新 */
void IMU_BiasKalman_Update(int16_t acc_x_lsb, int16_t acc_y_lsb, int16_t acc_z_lsb,
                           int16_t gyro_x_lsb, int16_t gyro_y_lsb, int16_t gyro_z_lsb,
                           float temperature_c, float dt_s, uint8_t chassis_stationary_hint,
                           float *gyro_x_dps, float *gyro_y_dps, float *gyro_z_dps)
{
    float delta_temperature;
    float current_bias_x;
    float current_bias_y;
    float current_bias_z;
    float corrected_x_dps;
    float corrected_y_dps;
    float corrected_z_dps;
    float acceleration_norm_g;
    float angular_rate_norm_dps;
    float ax;
    float ay;
    float az;
    uint8_t instantaneously_stationary;

    /* 限制异常 dt 和温差，避免单次异常值破坏滤波状态。 */
    dt_s = clamp_float(dt_s, 0.001f, 0.100f);
    delta_temperature = clamp_float(temperature_c - reference_temperature_c,
                                    -KALMAN_MAX_TEMP_DELTA_C, KALMAN_MAX_TEMP_DELTA_C);
    current_temperature_delta_c = delta_temperature;

    /* 1. 卡尔曼预测。 */
    bias_axis_predict(&bias_x, dt_s);
    bias_axis_predict(&bias_y, dt_s);
    bias_axis_predict(&bias_z, dt_s);

    /* 2. 根据当前温度计算每轴零偏并换算成 °/s。 */
    current_bias_x = bias_axis_value(&bias_x, delta_temperature);
    current_bias_y = bias_axis_value(&bias_y, delta_temperature);
    current_bias_z = bias_axis_value(&bias_z, delta_temperature);

    corrected_x_dps = ((float)gyro_x_lsb - current_bias_x) / GYRO_LSB_PER_DPS;
    corrected_y_dps = ((float)gyro_y_lsb - current_bias_y) / GYRO_LSB_PER_DPS;
    corrected_z_dps = ((float)gyro_z_lsb - current_bias_z) / GYRO_LSB_PER_DPS;

    /* 3. 计算加速度模长和角速度模长，用于静止判定。 */
    ax = (float)acc_x_lsb / ACC_LSB_PER_G;
    ay = (float)acc_y_lsb / ACC_LSB_PER_G;
    az = (float)acc_z_lsb / ACC_LSB_PER_G;
    acceleration_norm_g = sqrtf(ax * ax + ay * ay + az * az);
    angular_rate_norm_dps =
        sqrtf(corrected_x_dps * corrected_x_dps + corrected_y_dps * corrected_y_dps +
              corrected_z_dps * corrected_z_dps);

    instantaneously_stationary = 0U;
    if (chassis_stationary_hint != 0U &&
        fabsf(acceleration_norm_g - 1.0f) <= STATIONARY_ACC_TOLERANCE_G &&
        angular_rate_norm_dps <= STATIONARY_GYRO_LIMIT_DPS)
    {
        instantaneously_stationary = 1U;
    }

    /* 4. 条件必须连续满足 1 s，避免瞬时停顿误触发。 */
    if (instantaneously_stationary != 0U)
    {
        stationary_time_s += dt_s;
        if (stationary_time_s >= STATIONARY_CONFIRM_TIME_S)
            stationary = 1U;
    }
    else
    {
        stationary_time_s = 0.0f;
        stationary = 0U;
    }

    if (stationary != 0U)
    {
        /* 静止原始角速度直接作为零偏与温度斜率的观测量。 */
        bias_axis_measure(&bias_x, (float)gyro_x_lsb, delta_temperature);
        bias_axis_measure(&bias_y, (float)gyro_y_lsb, delta_temperature);
        bias_axis_measure(&bias_z, (float)gyro_z_lsb, delta_temperature);

        /* ZARU：静止时输出精确零角速度，不再积分传感器噪声。 */
        corrected_x_dps = 0.0f;
        corrected_y_dps = 0.0f;
        corrected_z_dps = 0.0f;
    }

    *gyro_x_dps = corrected_x_dps;
    *gyro_y_dps = corrected_y_dps;
    *gyro_z_dps = corrected_z_dps;
}

float IMU_BiasKalman_GetBiasX(void)
{
    return bias_axis_value(&bias_x, current_temperature_delta_c);
}

float IMU_BiasKalman_GetBiasY(void)
{
    return bias_axis_value(&bias_y, current_temperature_delta_c);
}

float IMU_BiasKalman_GetBiasZ(void)
{
    return bias_axis_value(&bias_z, current_temperature_delta_c);
}

float IMU_BiasKalman_GetZSlope(void)
{
    return bias_z.slope;
}

uint8_t IMU_BiasKalman_IsStationary(void)
{
    return stationary;
}

uint32_t IMU_BiasKalman_GetStationaryTimeMs(void)
{
    return (uint32_t)(stationary_time_s * 1000.0f);
}
