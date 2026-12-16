/*
 * 文件：control.c
 * 作用：执行 5 ms 电机硬实时闭环、四驱橡胶轮滑移转向运动学、
 *       带低速死区补偿的增量式 PI 控制器、蓝牙差速遥控（带 PD 航向保持）及任务节拍生成。
 */

#include "control.h"

#define VX_CALIBRATION 1.0f
#define VZ_CALIBRATION 1.0f

#define DEG_TO_RAD (3.14159265f / 180.0f)
#define REMOTE_HEADING_MAX_WZ_RADPS 0.35f
#define REMOTE_HEADING_DEADBAND_DEG 0.50f
#define REMOTE_HEADING_POLARITY 1.0f
#define BLUETOOTH_SPEED_LEVEL_MAX 4U
#define BLUETOOTH_SPEED_MIN_MMPS 150U
#define BLUETOOTH_SPEED_STEP_MMPS 50U

#define STATIONARY_ENCODER_LIMIT 2
#define STATIONARY_TARGET_LIMIT 0.25f

static u8 remote_heading_hold_active = 0U;
Motor_parameter MOTOR_A, MOTOR_B, MOTOR_C, MOTOR_D;

static u8 Chassis_Stationary_Hint(void)
{
    if (MOTOR_A.Target < -STATIONARY_TARGET_LIMIT || MOTOR_A.Target > STATIONARY_TARGET_LIMIT ||
        MOTOR_B.Target < -STATIONARY_TARGET_LIMIT || MOTOR_B.Target > STATIONARY_TARGET_LIMIT ||
        MOTOR_C.Target < -STATIONARY_TARGET_LIMIT || MOTOR_C.Target > STATIONARY_TARGET_LIMIT ||
        MOTOR_D.Target < -STATIONARY_TARGET_LIMIT || MOTOR_D.Target > STATIONARY_TARGET_LIMIT)
    {
        return 0U;
    }

    if (MOTOR_A.Encoder < -STATIONARY_ENCODER_LIMIT || MOTOR_A.Encoder > STATIONARY_ENCODER_LIMIT ||
        MOTOR_B.Encoder < -STATIONARY_ENCODER_LIMIT || MOTOR_B.Encoder > STATIONARY_ENCODER_LIMIT ||
        MOTOR_C.Encoder < -STATIONARY_ENCODER_LIMIT || MOTOR_C.Encoder > STATIONARY_ENCODER_LIMIT ||
        MOTOR_D.Encoder < -STATIONARY_ENCODER_LIMIT || MOTOR_D.Encoder > STATIONARY_ENCODER_LIMIT)
    {
        return 0U;
    }

    return 1U;
}

static u16 Bluetooth_LinearSpeedMmps(void)
{
    u8 level = Bluetooth_Speed_Level;
    if (level > BLUETOOTH_SPEED_LEVEL_MAX)
        level = BLUETOOTH_SPEED_LEVEL_MAX;
    return (u16)(BLUETOOTH_SPEED_MIN_MMPS + level * BLUETOOTH_SPEED_STEP_MMPS);
}

static float Bluetooth_TurnSpeedRadps(void)
{
    u8 level = Bluetooth_Speed_Level;
    if (level > BLUETOOTH_SPEED_LEVEL_MAX)
        level = BLUETOOTH_SPEED_LEVEL_MAX;
    return 0.60f + 0.15f * (float)level;
}

static float Wrap_Angle_180(float angle_deg)
{
    while (angle_deg > 180.0f)
        angle_deg -= 360.0f;
    while (angle_deg < -180.0f)
        angle_deg += 360.0f;
    return angle_deg;
}

static void Remote_Heading_Reset(void)
{
    Yaw_set = Yaw;
    remote_heading_hold_active = 0U;
}

static float Remote_Heading_Correction(void)
{
    float yaw_error_deg;
    float yaw_error_rad;
    float gyro_z_radps;
    float wz_correction;

    if (remote_heading_hold_active == 0U)
    {
        Yaw_set = Yaw;
        remote_heading_hold_active = 1U;
    }

    yaw_error_deg = Wrap_Angle_180(Yaw_set - Yaw);
    if ((yaw_error_deg > -REMOTE_HEADING_DEADBAND_DEG) &&
        (yaw_error_deg < REMOTE_HEADING_DEADBAND_DEG))
    {
        yaw_error_deg = 0.0f;
    }

    yaw_error_rad = yaw_error_deg * DEG_TO_RAD;
    gyro_z_radps = Gyro_z * DEG_TO_RAD;
    wz_correction = REMOTE_HEADING_POLARITY * (Yaw_Kp * yaw_error_rad - Yaw_Kd * gyro_z_radps);

    if (wz_correction > REMOTE_HEADING_MAX_WZ_RADPS)
        wz_correction = REMOTE_HEADING_MAX_WZ_RADPS;
    else if (wz_correction < -REMOTE_HEADING_MAX_WZ_RADPS)
        wz_correction = -REMOTE_HEADING_MAX_WZ_RADPS;

    return wz_correction;
}

/*
 * 蓝牙（USART1）橡胶轮滑移转向遥控映射：
 *   1 (A): 前进（自动启用 IMU 直线航向保持）
 *   2 (B): 右前弧线转弯
 *   3 (C) / 10 (J): 原地右转
 *   4 (D): 右后弧线倒车
 *   5 (E): 后退（自动启用 IMU 直线航向保持）
 *   6 (F): 左后弧线倒车
 *   7 (G) / 9 (I): 原地左转
 *   8 (H): 左前弧线转弯
 *   X/Y 调速度，K/L 减小/增大弧线半径，M 恢复默认半径。原地转速仍随速度档位变化。
 *   R 切 ROS2 模式，T 切蓝牙模式，Q 一键切换 ROS2<->蓝牙，O 切换 OLED 主页/PI 调试页。
 *   0 (Z): 停车
 */
void Bluetooth_Skid_Control(void)
{
    float speed_mps = (float)Bluetooth_LinearSpeedMmps() * 0.001f;
    float turn_radps = Bluetooth_TurnSpeedRadps();
    const u16 radius_mm = Bluetooth_Radius_Mm;
    const float arc_radps = speed_mps * 1000.0f / (float)radius_mm;
    float vx_mps = 0.0f;
    float wz_radps = 0.0f;
    u8 straight_hold = 0U;

    switch (Usart1_control_flag)
    {
    case 1: /* A：直线前进 */
        vx_mps = speed_mps;
        straight_hold = 1U;
        break;
    case 2: /* B：右前转弯 */
        vx_mps = speed_mps;
        wz_radps = -arc_radps;
        break;
    case 3:  /* C：右转 */
    case 10: /* J：右转 */
        wz_radps = -turn_radps;
        break;
    case 4: /* D：右后倒车 */
        vx_mps = -speed_mps;
        wz_radps = arc_radps;
        break;
    case 5: /* E：直线后退 */
        vx_mps = -speed_mps;
        straight_hold = 1U;
        break;
    case 6: /* F：左后倒车 */
        vx_mps = -speed_mps;
        wz_radps = -arc_radps;
        break;
    case 7: /* G：左转 */
    case 9: /* I：左转 */
        wz_radps = turn_radps;
        break;
    case 8: /* H：左前转弯 */
        vx_mps = speed_mps;
        wz_radps = arc_radps;
        break;
    default:
        break;
    }

    if (straight_hold)
        wz_radps = Remote_Heading_Correction();
    else
        Remote_Heading_Reset();

    Drive_Twist(vx_mps, wz_radps);
}

/* 10 ms (100 Hz) IMU 任务：读取 ICM20602 六轴与温度，更新零偏卡尔曼与 Mahony 四元数姿态。 */
void IMU_Task_10ms(float dt_s)
{
    get_icm20602_motion6_simspi();

    IMU_BiasKalman_Update(icm_acc_x, icm_acc_y, icm_acc_z, icm_gyro_x, icm_gyro_y, icm_gyro_z,
                          icm_temperature_c, dt_s, Chassis_Stationary_Hint(), &Gyro_x, &Gyro_y,
                          &Gyro_z);

    icm_gyro_bias_x = IMU_BiasKalman_GetBiasX();
    icm_gyro_bias_y = IMU_BiasKalman_GetBiasY();
    icm_gyro_bias_z = IMU_BiasKalman_GetBiasZ();

    Acc_x = (float)icm_acc_x / 4096.0f;
    Acc_y = (float)icm_acc_y / 4096.0f;
    Acc_z = (float)icm_acc_z / 4096.0f;
    IMUupdate(Gyro_x * DEG_TO_RAD, Gyro_y * DEG_TO_RAD, Gyro_z * DEG_TO_RAD, Acc_x, Acc_y, Acc_z,
              dt_s);
}

/*
 * TIM7 1 kHz 硬件定时中断调度：
 *   - 每 5 ms (200 Hz)：编码器采样 -> 模式切换/超时保护 -> ROS2 或蓝牙控制 -> PI -> PWM
 *   - 每 10 ms (100 Hz)：置位 task_flag_10ms
 *   - 每 100 ms (10 Hz)：置位 task_flag_100ms
 */
void Data_collection(void)
{
    static ROS_CommandSnapshot active_cmd;
    static u32 last_ros_command_sequence;
    static u16 ros_command_age_ms = ROS_COMMAND_TIMEOUT_MS;
    static u8 last_mode_choose = 0xFFU;

    static u8 time_5ms;
    static u8 time_10ms;
    static u8 time_100ms;

    ROS_CommandSnapshot snap;

    system_time_ms++;
    time_5ms++;
    time_10ms++;
    time_100ms++;

    if (time_5ms >= 5U)
    {
        MOTOR_A.Encoder = Read_Encoder(5);
        MOTOR_B.Encoder = -Read_Encoder(4);
        MOTOR_C.Encoder = -Read_Encoder(3);
        MOTOR_D.Encoder = Read_Encoder(2);

        Encoder_Left_Front += MOTOR_A.Encoder;
        Encoder_Right_Front += MOTOR_B.Encoder;
        Encoder_Left_Back += MOTOR_C.Encoder;
        Encoder_Right_Back += MOTOR_D.Encoder;
        calib_sample_count++;

        ROS_Command_GetSnapshot(&snap);

        if (snap.sequence != last_ros_command_sequence)
        {
            active_cmd = snap;
            last_ros_command_sequence = snap.sequence;
            ros_command_age_ms = 0U;
        }
        else if (ros_command_age_ms < ROS_COMMAND_TIMEOUT_MS)
        {
            ros_command_age_ms += 5U;
            if (ros_command_age_ms > ROS_COMMAND_TIMEOUT_MS)
                ros_command_age_ms = ROS_COMMAND_TIMEOUT_MS;
        }

        /* 切换 ROS / 蓝牙模式时清空旧指令并重置航向锁存，防突跳 */
        if (last_mode_choose != mode_choose)
        {
            Remote_Heading_Reset();
            Usart1_control_flag = 0U;
            ros_command_age_ms = ROS_COMMAND_TIMEOUT_MS;
            last_ros_command_sequence = snap.sequence;
            last_mode_choose = mode_choose;
        }

        if (mode_choose)
        {
            if (ros_command_age_ms < ROS_COMMAND_TIMEOUT_MS)
            {
                USART3_SetCmdActiveFlag(1U);
                active_cmd_mode = active_cmd.mode;
                if (active_cmd.mode == ROS_CMD_MODE_WHEEL)
                {
                    Drive_Wheel_Speeds((float)active_cmd.vl_mmps * 0.001f,
                                       (float)active_cmd.vr_mmps * 0.001f);
                }
                else
                {
                    Drive_Twist((float)active_cmd.vx_mmps * 0.001f,
                                (float)active_cmd.wz_mradps * 0.001f);
                }
            }
            else
            {
                USART3_SetCmdActiveFlag(0U);
                Drive_Wheel_Speeds(0.0f, 0.0f);
            }
        }
        else
        {
            /* 蓝牙遥控模式（此时 100 Hz 串口遥测照常上传，方便蓝牙手驾造滑移数据时在 3588 端直接录 bag！） */
            USART3_SetCmdActiveFlag(Usart1_control_flag != 0U ? 1U : 0U);
            Bluetooth_Skid_Control();
        }

        Set_Pwm((int)MOTOR_A.Motor_Pwm, (int)MOTOR_B.Motor_Pwm, (int)MOTOR_C.Motor_Pwm,
                (int)MOTOR_D.Motor_Pwm);
        time_5ms = 0U;
    }

    if (time_10ms >= 10U)
    {
        task_flag_10ms = 1U;
        time_10ms = 0U;
    }
    if (time_100ms >= 100U)
    {
        task_flag_100ms = 1U;
        time_100ms = 0U;
    }
}

void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) == SET)
    {
        Data_collection();
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    }
}

int myabs(int a)
{
    return (a < 0) ? -a : a;
}

void Set_Pwm(int motor_a, int motor_b, int motor_c, int motor_d)
{
    if (motor_a > MOTOR_PWM_LIMIT)
        motor_a = MOTOR_PWM_LIMIT;
    if (motor_a < -MOTOR_PWM_LIMIT)
        motor_a = -MOTOR_PWM_LIMIT;
    if (motor_b > MOTOR_PWM_LIMIT)
        motor_b = MOTOR_PWM_LIMIT;
    if (motor_b < -MOTOR_PWM_LIMIT)
        motor_b = -MOTOR_PWM_LIMIT;
    if (motor_c > MOTOR_PWM_LIMIT)
        motor_c = MOTOR_PWM_LIMIT;
    if (motor_c < -MOTOR_PWM_LIMIT)
        motor_c = -MOTOR_PWM_LIMIT;
    if (motor_d > MOTOR_PWM_LIMIT)
        motor_d = MOTOR_PWM_LIMIT;
    if (motor_d < -MOTOR_PWM_LIMIT)
        motor_d = -MOTOR_PWM_LIMIT;

    if (motor_a < 0)
        AIN2 = 0, AIN1 = 1;
    else
        AIN2 = 1, AIN1 = 0;
    PWMA = myabs(motor_a);

    if (motor_b < 0)
        BIN2 = 0, BIN1 = 1;
    else
        BIN2 = 1, BIN1 = 0;
    PWMB = myabs(motor_b);

    if (motor_c > 0)
        CIN2 = 0, CIN1 = 1;
    else
        CIN2 = 1, CIN1 = 0;
    PWMC = myabs(motor_c);

    if (motor_d > 0)
        DIN2 = 0, DIN1 = 1;
    else
        DIN2 = 1, DIN1 = 0;
    PWMD = myabs(motor_d);
}

static int Incremental_PI_WithDeadzone(float encoder, float target, float *pi_pwm, float *last_bias)
{
    float bias;
    float ff;
    float total;
    float max_pi;

    if ((target > -0.05f) && (target < 0.05f))
    {
        *pi_pwm = 0.0f;
        *last_bias = 0.0f;
        return 0;
    }

    bias = (target - encoder) * 0.5f;
    *pi_pwm += Velocity_KP * (bias - *last_bias) + Velocity_KI * bias;
    *last_bias = bias;

    max_pi = (float)MOTOR_PWM_LIMIT - MOTOR_DEADZONE_PWM;
    if (*pi_pwm > max_pi)
        *pi_pwm = max_pi;
    else if (*pi_pwm < -max_pi)
        *pi_pwm = -max_pi;

    ff = (target > 0.0f) ? MOTOR_DEADZONE_PWM : -MOTOR_DEADZONE_PWM;
    total = *pi_pwm + ff;

    if (total > (float)MOTOR_PWM_LIMIT)
        total = (float)MOTOR_PWM_LIMIT;
    else if (total < -(float)MOTOR_PWM_LIMIT)
        total = -(float)MOTOR_PWM_LIMIT;

    return (int)total;
}

static int PI_WheelA(float encoder, float target)
{
    static float pi_pwm, last_bias;
    return Incremental_PI_WithDeadzone(encoder, target, &pi_pwm, &last_bias);
}

static int PI_WheelB(float encoder, float target)
{
    static float pi_pwm, last_bias;
    return Incremental_PI_WithDeadzone(encoder, target, &pi_pwm, &last_bias);
}

static int PI_WheelC(float encoder, float target)
{
    static float pi_pwm, last_bias;
    return Incremental_PI_WithDeadzone(encoder, target, &pi_pwm, &last_bias);
}

static int PI_WheelD(float encoder, float target)
{
    static float pi_pwm, last_bias;
    return Incremental_PI_WithDeadzone(encoder, target, &pi_pwm, &last_bias);
}

void Drive_Wheel_Speeds(float v_left_mps, float v_right_mps)
{
    MOTOR_A.Target = v_left_mps * MPS_TO_ENCODER_PER_PERIOD;
    MOTOR_B.Target = v_right_mps * MPS_TO_ENCODER_PER_PERIOD;
    MOTOR_C.Target = v_left_mps * MPS_TO_ENCODER_PER_PERIOD;
    MOTOR_D.Target = v_right_mps * MPS_TO_ENCODER_PER_PERIOD;

    MOTOR_A.Motor_Pwm = (float)PI_WheelA((float)MOTOR_A.Encoder, -MOTOR_A.Target);
    MOTOR_B.Motor_Pwm = (float)PI_WheelB((float)MOTOR_B.Encoder, -MOTOR_B.Target);
    MOTOR_C.Motor_Pwm = (float)PI_WheelC((float)MOTOR_C.Encoder, MOTOR_C.Target);
    MOTOR_D.Motor_Pwm = (float)PI_WheelD((float)MOTOR_D.Encoder, MOTOR_D.Target);
}

void Drive_Twist(float vx_mps, float wz_radps)
{
    float v_left_mps;
    float v_right_mps;

    vx_mps *= VX_CALIBRATION;
    wz_radps *= VZ_CALIBRATION;

    v_left_mps = vx_mps - wz_radps * SKID_EFF_HALF_TRACK_M;
    v_right_mps = vx_mps + wz_radps * SKID_EFF_HALF_TRACK_M;

    Drive_Wheel_Speeds(v_left_mps, v_right_mps);
}
