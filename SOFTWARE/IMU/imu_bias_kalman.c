/*
 * 文件：imu_bias_kalman.c
 * 功能：检测底盘静止状态，在线估计陀螺仪零偏（bias）及其温度漂移斜率，
 *       并在静止时强制置零角速度输出（ZARU，Zero Angular Rate Update），
 *       以提升姿态估计精度。
 *
 * 算法核心：二状态卡尔曼滤波器，状态量为 [bias_at_reference, slope]，
 *         观测值为静止时的陀螺仪原始输出。
 *         模型假设零偏随温度线性变化：bias(T) = bias_ref + slope * (T - T_ref)。
 */

#include "imu_bias_kalman.h"
#include <math.h>

/*--------------------------- 物理量程参数 ---------------------------*/
/* ICM20602 加速度计：±8 g 量程，灵敏度 4096 LSB/g */
#define ACC_LSB_PER_G           4096.0f
/* ICM20602 陀螺仪：±250 °/s 量程，灵敏度 131 LSB/(°/s) */
#define GYRO_LSB_PER_DPS        131.0f

/*--------------------------- 静止检测阈值 ---------------------------*/
/* 加速度模长相对于 1g 的容许偏差（无量纲） */
#define STATIONARY_ACC_TOLERANCE_G     0.06f
/* 角速度模长上限（°/s），超过此值认为运动 */
#define STATIONARY_GYRO_LIMIT_DPS      1.0f
/* 连续满足静止条件所需时间（秒），用于防抖 */
#define STATIONARY_CONFIRM_TIME_S      1.0f

/*--------------------------- 卡尔曼滤波器参数 -----------------------*/
/* 观测噪声方差（LSB²），反映陀螺仪测量噪声 */
#define KALMAN_GYRO_MEASUREMENT_R_LSB2         64.0f
/* 零偏状态过程噪声（LSB²/秒），允许零偏随时间缓慢变化 */
#define KALMAN_BIAS_PROCESS_Q_LSB2_PER_S       0.02f
/* 温度斜率状态过程噪声（(LSB/°C)²/秒），允许斜率缓慢变化 */
#define KALMAN_SLOPE_PROCESS_Q_PER_S           0.00002f
/* 允许的最大温差（°C），防止异常温度值破坏滤波 */
#define KALMAN_MAX_TEMP_DELTA_C                35.0f
/* 温度斜率限幅值（LSB/°C），防止估计发散 */
#define KALMAN_MAX_SLOPE_LSB_PER_C             10.0f

/*--------------------------- 状态结构体 -----------------------------*/
/* 单个轴的卡尔曼滤波器状态 */
typedef struct
{
    float bias_at_reference;    /* 参考温度下的零偏估计值（LSB） */
    float slope;                /* 零偏温度斜率估计值（LSB/°C） */
    float p00;                  /* 零偏估计方差 */
    float p01;                  /* 零偏与斜率的协方差 */
    float p11;                  /* 斜率估计方差 */
} BiasKalmanAxis;

/*--------------------------- 全局变量 -------------------------------*/
static BiasKalmanAxis bias_x;           /* X 轴滤波器 */
static BiasKalmanAxis bias_y;           /* Y 轴滤波器 */
static BiasKalmanAxis bias_z;           /* Z 轴滤波器 */
static float reference_temperature_c;   /* 参考温度（°C），即出厂或启动时温度 */
static float current_temperature_delta_c; /* 当前温差（T - T_ref） */
static float stationary_time_s;         /* 当前已连续静止的累计时间（秒） */
static uint8_t stationary;              /* 静止标志：1 表示已稳定静止 */

/*--------------------------- 工具函数 -------------------------------*/
/**
 * @brief 将数值钳制在指定范围内
 */
static float clamp_float(float value, float minimum, float maximum)
{
    if (value < minimum)
        return minimum;
    if (value > maximum)
        return maximum;
    return value;
}

/**
 * @brief 初始化单轴卡尔曼滤波器
 * @param axis          滤波器结构体指针
 * @param initial_bias  初始零偏估计值（LSB）
 */
static void bias_axis_init(BiasKalmanAxis *axis, float initial_bias)
{
    axis->bias_at_reference = initial_bias; /* 初始值通常来自启动标定 */
    axis->slope = 0.0f;                     /* 初始斜率假设为 0 */
    axis->p00 = 4.0f;                       /* 初始方差，反映对初始值的置信度 */
    axis->p01 = 0.0f;                       /* 初始协方差为 0 */
    axis->p11 = 4.0f;                       /* 斜率初始方差 */
}

/**
 * @brief 根据当前温差计算当前零偏值
 * @param axis             滤波器指针
 * @param delta_temperature 当前温差 (T - T_ref)
 * @return 当前零偏估计值（LSB）
 */
static float bias_axis_value(const BiasKalmanAxis *axis, float delta_temperature)
{
    return axis->bias_at_reference + axis->slope * delta_temperature;
}

/**
 * @brief 卡尔曼预测步骤：状态协方差随时间增加不确定性
 * @param axis  滤波器指针
 * @param dt_s  时间步长（秒）
 */
static void bias_axis_predict(BiasKalmanAxis *axis, float dt_s)
{
    /* 零偏过程噪声：随时间累积，允许零偏缓慢变化 */
    axis->p00 += KALMAN_BIAS_PROCESS_Q_LSB2_PER_S * dt_s;
    /* 斜率过程噪声：随时间累积，允许斜率缓慢变化 */
    axis->p11 += KALMAN_SLOPE_PROCESS_Q_PER_S * dt_s;
    /* 协方差 p01 不变（状态转移矩阵为单位矩阵） */
}

/**
 * @brief 卡尔曼更新步骤：利用静止时的陀螺仪观测值更新状态
 * @param axis                滤波器指针
 * @param raw_gyro_lsb        当前原始陀螺仪读数（LSB）
 * @param delta_temperature   当前温差
 */
static void bias_axis_measure(BiasKalmanAxis *axis, float raw_gyro_lsb, float delta_temperature)
{
    float innovation;           /* 新息（观测值与预测值之差） */
    float innovation_variance;  /* 新息方差 */
    float hp0, hp1;             /* H * P 的中间变量 */
    float k0, k1;               /* 卡尔曼增益（两个状态） */
    float old_p00, old_p01, old_p11;
    float new_p01_a, new_p01_b;

    /* 保存旧的协方差 */
    old_p00 = axis->p00;
    old_p01 = axis->p01;
    old_p11 = axis->p11;

    /* 观测矩阵 H = [1, ΔT]，因为观测量 z = bias_ref + slope * ΔT + 噪声 */
    hp0 = old_p00 + delta_temperature * old_p01;
    hp1 = old_p01 + delta_temperature * old_p11;

    /* 新息方差 S = H * P * H^T + R */
    innovation_variance = hp0 + delta_temperature * hp1 + KALMAN_GYRO_MEASUREMENT_R_LSB2;

    /* 防止数值异常导致除零 */
    if (innovation_variance <= 0.0f)
        return;

    /* 计算卡尔曼增益 */
    k0 = hp0 / innovation_variance;
    k1 = hp1 / innovation_variance;

    /* 新息：观测值 - 预测值 */
    innovation = raw_gyro_lsb - bias_axis_value(axis, delta_temperature);

    /* 更新状态估计 */
    axis->bias_at_reference += k0 * innovation;
    axis->slope += k1 * innovation;
    /* 斜率限幅，防止物理上不可能的值 */
    axis->slope = clamp_float(axis->slope, -KALMAN_MAX_SLOPE_LSB_PER_C, KALMAN_MAX_SLOPE_LSB_PER_C);

    /* 更新协方差矩阵（保持对称性） */
    axis->p00 = old_p00 - k0 * hp0;
    new_p01_a = old_p01 - k0 * hp1;
    new_p01_b = old_p01 - k1 * hp0;
    axis->p01 = 0.5f * (new_p01_a + new_p01_b);  /* 强制对称 */
    axis->p11 = old_p11 - k1 * hp1;

    /* 防止方差过小导致无法跟踪后续变化 */
    if (axis->p00 < 0.0001f)
        axis->p00 = 0.0001f;
    if (axis->p11 < 0.0001f)
        axis->p11 = 0.0001f;
}

/*--------------------------- 对外接口函数 ---------------------------*/

/**
 * @brief 初始化 IMU 零偏卡尔曼滤波器
 * @param bias_x_lsb     X 轴初始零偏（LSB），通常来自启动标定
 * @param bias_y_lsb     Y 轴初始零偏（LSB）
 * @param bias_z_lsb     Z 轴初始零偏（LSB）
 * @param temperature_c  启动时的温度（°C），作为参考温度
 */
void IMU_BiasKalman_Init(float bias_x_lsb, float bias_y_lsb, float bias_z_lsb, float temperature_c)
{
    bias_axis_init(&bias_x, bias_x_lsb);
    bias_axis_init(&bias_y, bias_y_lsb);
    bias_axis_init(&bias_z, bias_z_lsb);
    reference_temperature_c = temperature_c;
    current_temperature_delta_c = 0.0f;
    stationary_time_s = 0.0f;
    stationary = 0U;
}

/**
 * @brief 执行一次卡尔曼滤波更新，并输出校正后的角速度（°/s）
 * @param acc_x_lsb         加速度 X 轴原始值（LSB）
 * @param acc_y_lsb         加速度 Y 轴原始值（LSB）
 * @param acc_z_lsb         加速度 Z 轴原始值（LSB）
 * @param gyro_x_lsb        陀螺仪 X 轴原始值（LSB）
 * @param gyro_y_lsb        陀螺仪 Y 轴原始值（LSB）
 * @param gyro_z_lsb        陀螺仪 Z 轴原始值（LSB）
 * @param temperature_c     当前温度（°C）
 * @param dt_s              上次调用到本次调用的时间间隔（秒）
 * @param chassis_stationary_hint  外部底盘静止提示（1 表示编码器判断静止）
 * @param gyro_x_dps        输出：校正后 X 轴角速度（°/s）
 * @param gyro_y_dps        输出：校正后 Y 轴角速度（°/s）
 * @param gyro_z_dps        输出：校正后 Z 轴角速度（°/s）
 */
void IMU_BiasKalman_Update(int16_t acc_x_lsb, int16_t acc_y_lsb, int16_t acc_z_lsb,
                           int16_t gyro_x_lsb, int16_t gyro_y_lsb, int16_t gyro_z_lsb,
                           float temperature_c, float dt_s, uint8_t chassis_stationary_hint,
                           float *gyro_x_dps, float *gyro_y_dps, float *gyro_z_dps)
{
    float delta_temperature;
    float current_bias_x, current_bias_y, current_bias_z;
    float corrected_x_dps, corrected_y_dps, corrected_z_dps;
    float acceleration_norm_g;
    float angular_rate_norm_dps;
    float ax, ay, az;
    uint8_t instantaneously_stationary;

    /* 限制 dt 和温差，防止异常值破坏滤波稳定性 */
    dt_s = clamp_float(dt_s, 0.001f, 0.100f);
    delta_temperature = clamp_float(temperature_c - reference_temperature_c,
                                    -KALMAN_MAX_TEMP_DELTA_C, KALMAN_MAX_TEMP_DELTA_C);
    current_temperature_delta_c = delta_temperature; /* 保存供查询使用 */

    /* 1. 卡尔曼预测（协方差随时间增加） */
    bias_axis_predict(&bias_x, dt_s);
    bias_axis_predict(&bias_y, dt_s);
    bias_axis_predict(&bias_z, dt_s);

    /* 2. 根据当前温度计算每轴零偏，并校正原始角速度（转换为 °/s） */
    current_bias_x = bias_axis_value(&bias_x, delta_temperature);
    current_bias_y = bias_axis_value(&bias_y, delta_temperature);
    current_bias_z = bias_axis_value(&bias_z, delta_temperature);

    corrected_x_dps = ((float)gyro_x_lsb - current_bias_x) / GYRO_LSB_PER_DPS;
    corrected_y_dps = ((float)gyro_y_lsb - current_bias_y) / GYRO_LSB_PER_DPS;
    corrected_z_dps = ((float)gyro_z_lsb - current_bias_z) / GYRO_LSB_PER_DPS;

    /* 3. 计算加速度模长（单位 g）和角速度模长（°/s），用于静止判定 */
    ax = (float)acc_x_lsb / ACC_LSB_PER_G;
    ay = (float)acc_y_lsb / ACC_LSB_PER_G;
    az = (float)acc_z_lsb / ACC_LSB_PER_G;
    acceleration_norm_g = sqrtf(ax * ax + ay * ay + az * az);
    angular_rate_norm_dps =
        sqrtf(corrected_x_dps * corrected_x_dps + corrected_y_dps * corrected_y_dps +
              corrected_z_dps * corrected_z_dps);

    /* 4. 瞬时静止条件：外部底盘静止提示 + 加速度接近 1g + 角速度足够小 */
    instantaneously_stationary = 0U;
    if (chassis_stationary_hint != 0U &&
        fabsf(acceleration_norm_g - 1.0f) <= STATIONARY_ACC_TOLERANCE_G &&
        angular_rate_norm_dps <= STATIONARY_GYRO_LIMIT_DPS)
    {
        instantaneously_stationary = 1U;
    }

    /* 5. 连续静止时间累积，防抖确认 */
    if (instantaneously_stationary != 0U)
    {
        stationary_time_s += dt_s;
        if (stationary_time_s >= STATIONARY_CONFIRM_TIME_S)
            stationary = 1U;   /* 进入稳定静止状态 */
    }
    else
    {
        stationary_time_s = 0.0f;  /* 复位计时器 */
        stationary = 0U;
    }

    /* 6. 只有在稳定静止状态下才进行卡尔曼更新，并执行 ZARU（输出零角速度） */
    if (stationary != 0U)
    {
        /* 静止时，原始陀螺仪读数即为零偏+噪声，直接作为观测值更新滤波器 */
        bias_axis_measure(&bias_x, (float)gyro_x_lsb, delta_temperature);
        bias_axis_measure(&bias_y, (float)gyro_y_lsb, delta_temperature);
        bias_axis_measure(&bias_z, (float)gyro_z_lsb, delta_temperature);

        /* ZARU：强制输出为零，避免积分漂移 */
        corrected_x_dps = 0.0f;
        corrected_y_dps = 0.0f;
        corrected_z_dps = 0.0f;
    }

    /* 输出校正后的角速度 */
    *gyro_x_dps = corrected_x_dps;
    *gyro_y_dps = corrected_y_dps;
    *gyro_z_dps = corrected_z_dps;
}

/*--------------------------- 查询接口 -------------------------------*/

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
