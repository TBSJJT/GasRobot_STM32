/*
 * 文件：control.c
 * 作用：执行底盘任务调度、麦克纳姆轮运动学、速度 PI 和遥控航向保持。

 */

#include "control.h"

/*
 * 实车标定系数。
 * 第一阶段全部设为 1.0，先验证单位和运动方向。
 * 完成直行、横移和旋转标定后再修改。
 */
#define VX_CALIBRATION (20.0f / 19.1f)
#define VY_CALIBRATION (20.0f / 19.0f)
#define VZ_CALIBRATION (180.0f / 173.4f)

/*
 * 遥控平移时的航向保持参数。
 * Yaw、Gyro_z 分别使用度和度/秒；Drive_Motor() 的角速度输入使用弧度/秒。
 * 若架空车轮测试时发现修正量会放大航向误差，可将 REMOTE_HEADING_POLARITY 改为 1.0f。
 */
#define DEG_TO_RAD (3.14159265f / 180.0f)
#define REMOTE_HEADING_MAX_WZ_RADPS 0.30f
#define REMOTE_HEADING_DEADBAND_DEG 0.50f
#define REMOTE_HEADING_POLARITY -1.0f
#define BLUETOOTH_SPEED_LEVEL_MAX 4U
#define BLUETOOTH_SPEED_MIN_MMPS 120U
#define BLUETOOTH_SPEED_STEP_MMPS 40U
#define STATIONARY_ENCODER_LIMIT 2
#define STATIONARY_TARGET_LIMIT 0.5f

static u8 remote_heading_hold_active = 0;// 遥控平移航向保持状态标志
Smooth_Control smooth_control; // 平滑控制中间变量，全向移动小车专用
Motor_parameter MOTOR_A, MOTOR_B, MOTOR_C, MOTOR_D;
u8 Gyro_flash_flag = 1; // 陀螺仪零点漂移刷新标志
extern u32 calib_sample_count;// 编码器累计采样数，用于里程统计和 ROS2 反馈

/* 目标速度和四轮编码器同时接近零，才允许 IMU 进入静止校零。 */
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
/* 蓝牙控制线速度 */
static u16 Bluetooth_LinearSpeedMmps(void)
{
    u8 level = Bluetooth_Speed_Level;
    if (level > BLUETOOTH_SPEED_LEVEL_MAX)
        level = BLUETOOTH_SPEED_LEVEL_MAX;
    return (u16)(BLUETOOTH_SPEED_MIN_MMPS + level * BLUETOOTH_SPEED_STEP_MMPS);
}
/* 蓝牙控制角速度 */
static float Bluetooth_TurnSpeedRadps(void)
{
    return 0.5f + 0.125f * Bluetooth_Speed_Level;
}
/* 角度归一化到 [-180, 180) */
static float Wrap_Angle_180(float angle_deg)
{
    while (angle_deg > 180.0f)
        angle_deg -= 360.0f;
    while (angle_deg < -180.0f)
        angle_deg += 360.0f;
    return angle_deg;
}
/* 重置遥控航向保持 */
static void Remote_Heading_Reset(void)
{
    Yaw_set = Yaw;
    remote_heading_hold_active = 0;
}
/* pd航向修正 */
static float Remote_Heading_Correction(void)
{
    float yaw_error_deg;
    float yaw_error_rad;
    float gyro_z_radps;
    float wz_correction;

    /* 每次开始平移时锁存当前航向，作为本次直行参考。 */
    if (remote_heading_hold_active == 0)
    {
        Yaw_set = Yaw;
        remote_heading_hold_active = 1;
    }
    /* 限幅 */
    yaw_error_deg = Wrap_Angle_180(Yaw_set - Yaw);
    if ((yaw_error_deg > -REMOTE_HEADING_DEADBAND_DEG) &&
        (yaw_error_deg < REMOTE_HEADING_DEADBAND_DEG))
    {
        yaw_error_deg = 0.0f;
    }
    /* 弧度转换 */
    yaw_error_rad = yaw_error_deg * DEG_TO_RAD;
    gyro_z_radps = Gyro_z * DEG_TO_RAD;
    /* PD控制器 */
    wz_correction = REMOTE_HEADING_POLARITY * (Yaw_Kp * yaw_error_rad - Yaw_Kd * gyro_z_radps);
    /* 限幅 */
    if (wz_correction > REMOTE_HEADING_MAX_WZ_RADPS)
        wz_correction = REMOTE_HEADING_MAX_WZ_RADPS;
    else if (wz_correction < -REMOTE_HEADING_MAX_WZ_RADPS)
        wz_correction = -REMOTE_HEADING_MAX_WZ_RADPS;

    return wz_correction;
}
/* imu 10ms任务，获取陀螺仪和加速度计数据，更新四元数姿态。*/
void IMU_Task_10ms(float dt_s)
{
    get_icm20602_motion6_simspi();

    IMU_BiasKalman_Update(icm_acc_x, icm_acc_y, icm_acc_z, icm_gyro_x, icm_gyro_y, icm_gyro_z,
                          icm_temperature_c, dt_s, Chassis_Stationary_Hint(), &Gyro_x, &Gyro_y,
                          &Gyro_z);

    /* 将在线估计零偏同步给显示与遥测模块，避免各模块使用不同零偏。 */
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
 * 1 ms中断调度入口。每5 ms执行编码器、指令超时、运动学、PI和PWM；
 * IMU、遥测、ADC与OLED由10/20/100 ms主循环任务处理。
 */
void Data_collection(void)
{
    /* ROS 速度命令在 5 ms 控制周期之间保持，直到收到新命令、超时或切换模式。 */
    static short auto_cmd_x_mmps;
    static short auto_cmd_y_mmps;
    static short auto_cmd_z_mradps;
    static u32 last_ros_command_sequence;
    static u16 ros_command_age_ms = ROS_COMMAND_TIMEOUT_MS;

    static u8 time_5ms;
    static u8 time_10ms;
    static u8 time_20ms;
    static u8 time_100ms;
    static u8 last_mode_choose = 0xFF;
    static u8 last_movement_choose = 0xFF;

    short received_x_mmps;
    short received_y_mmps;
    short received_z_mradps;
    u32 received_sequence;

    system_time_ms++;
    time_5ms++;
    time_10ms++;
    time_20ms++;
    time_100ms++;

    if (time_5ms >= 5U)
    {
        /* 读取本周期的四轮编码器增量；符号已统一到底盘坐标系。 */
        MOTOR_A.Encoder = Read_Encoder(5);
        MOTOR_B.Encoder = -Read_Encoder(4);
        MOTOR_C.Encoder = -Read_Encoder(3);
        MOTOR_D.Encoder = Read_Encoder(2);

        Encoder_Left_Front += MOTOR_A.Encoder;
        Encoder_Right_Front += MOTOR_B.Encoder;
        Encoder_Left_Back += MOTOR_C.Encoder;
        Encoder_Right_Back += MOTOR_D.Encoder;
        calib_sample_count++;

        /* 原子获取 USART3 中断最近接收的 ROS 速度命令。 */
        ROS_Command_GetSnapshot(&received_x_mmps, &received_y_mmps, &received_z_mradps,
                                &received_sequence);

        if (received_sequence != last_ros_command_sequence)
        {
            auto_cmd_x_mmps = received_x_mmps;
            auto_cmd_y_mmps = received_y_mmps;
            auto_cmd_z_mradps = received_z_mradps;
            last_ros_command_sequence = received_sequence;
            ros_command_age_ms = 0U;
        }
        else if (ros_command_age_ms < ROS_COMMAND_TIMEOUT_MS)
        {
            ros_command_age_ms += 5U;
            if (ros_command_age_ms > ROS_COMMAND_TIMEOUT_MS)
                ros_command_age_ms = ROS_COMMAND_TIMEOUT_MS;
        }

        /* 切换控制源或底盘模型后清空旧命令，必须等待一帧新的 ROS 命令。 */
        if (last_mode_choose != mode_choose || last_movement_choose != Movement_choose)
        {
            Remote_Heading_Reset();
            auto_cmd_x_mmps = 0;
            auto_cmd_y_mmps = 0;
            auto_cmd_z_mradps = 0;
            ros_command_age_ms = ROS_COMMAND_TIMEOUT_MS;
            last_ros_command_sequence = received_sequence;
            last_mode_choose = mode_choose;
            last_movement_choose = Movement_choose;
        }

        if (mode_choose)
        {
            /* ROS 命令超时后目标速度强制归零，防止通信中断时继续运动。 */
            if (ros_command_age_ms < ROS_COMMAND_TIMEOUT_MS)
            {
                Drive_Motor(auto_cmd_x_mmps / 1000.0f, -auto_cmd_y_mmps / 1000.0f,
                            auto_cmd_z_mradps / 1000.0f);
            }
            else
            {
                Drive_Motor(0.0f, 0.0f, 0.0f);
            }
        }
        else if (Movement_choose)
        {
            Bluetooth_Mec_transform();
        }
        else
        {
            Bluetooth_Akm_transform();
        }

        Set_Pwm(MOTOR_A.Motor_Pwm, MOTOR_B.Motor_Pwm, MOTOR_C.Motor_Pwm, MOTOR_D.Motor_Pwm);
        time_5ms = 0U;
    }

    /* 非实时任务只置标志，实际工作放到主循环，缩短中断执行时间。 */
    if (time_10ms >= 10U)
    {
        task_flag_10ms = 1U;
        time_10ms = 0U;
    }
    if (time_20ms >= 20U)
    {
        task_flag_20ms = 1U;
        time_20ms = 0U;
    }
    if (time_100ms >= 100U)
    {
        task_flag_100ms = 1U;
        time_100ms = 0U;
    }
}

/**************************************************************************
函数功能: 1ms定时中断控制整个系统运行(TIM7)
入口参数：无
返回  值：无
**************************************************************************/
void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) == SET) // TIM7 每 1 ms 产生一次更新中断
    {
        time_show_control += 1;                     // 累计系统运行时间
        Data_collection();                          // 驱动 5/10/20/100 ms 分时任务
        TIM_ClearITPendingBit(TIM7, TIM_IT_Update); // 清除中断标志
    }
}
/**************************************************************************
函数功能：串口屏控制函数  （切换页面  显示数据  步进电机控制  舵机控制等）
入口参数：无
返回  值：无
**************************************************************************/
void HMI_control()
{

    /********************页面切换***************/
    if (HMI_Res == 0 && Res_Flag == 1)
    { // 切换主页
        HMISends("page 0");
        HMISendb(0xFF);
        HMI_DATA_flag = 0;
        Res_Flag = 0;
    }
    else if (HMI_Res == 1 && Res_Flag == 1)
    { // 切换系统控制页面
        HMISends("page 1");
        HMISendb(0xFF);
        Res_Flag = 0;
    }
    else if (HMI_Res == 2 && Res_Flag == 1)
    { // 切换系统数据页面
        HMISends("page 2");
        HMISendb(0xFF);
        Res_Flag = 0;
    }
    else if (HMI_Res == 3 && Res_Flag == 1)
    { // 切换密码登录界面
        HMISends("page 3");
        HMISendb(0xFF);
        HMI_Cell_Con("n0", "val", rand_num % 10);
        Res_Flag = 0;
    }
    else if (HMI_Res == 4 && Res_Flag == 1)
    { // 切换系统控制页面
        HMISends("page 4");
        HMISendb(0xFF);
        HMI_Cell_Con("sw0", "val", LED0);
        HMI_Cell_Con("sw1", "val", LED1);
        HMI_Cell_Con("sw2", "val", BEEP);
        Res_Flag = 0;
    }
    else if (HMI_Res == 5 && Res_Flag == 1)
    { // 串口屏设置页面
        HMISends("page 5");
        HMISendb(0xFF);
        Res_Flag = 0;
    }
    else if (HMI_Res == 6 && Res_Flag == 1)
    { // ROS控制页面
        HMISends("page 6");
        HMISendb(0xFF);
        HMI_Cell_Con("sw0", "val", !mode_choose);
        HMI_Cell_Con("sw1", "val", !Movement_choose);
        HMI_Cell_Con("n0", "val", Bluetooth_LinearSpeedMmps());
        // HMI_Music(1,12,0);
        Res_Flag = 0;
    }
    else if (HMI_Res == 7 && Res_Flag == 1)
    { // STM32数据显示页面
        HMISends("page 7");
        HMISendb(0xFF);
        HMI_DATA_flag = 1;
        Res_Flag = 0;
    }
    else if (HMI_Res == 8 && Res_Flag == 1)
    { // WS2812 灯光控制页面
        HMISends("page 8");
        HMISendb(0xFF);
        Res_Flag = 0;
    }

    else if (HMI_Res == 170 && Res_Flag == 1)
    { // 管理员权限已获取
        Pass_flag = 1;
        HMISends("page 0");
        HMISendb(0xFF);
        HMI_Cell_Con("passflag", "val", Pass_flag);
        Res_Flag = 0;
    }
    /********************页面4系统外设操控***************/
    else if (HMI_Res == 16 && Res_Flag == 1)
    { // LED0
        LED0 = !LED0;
        Res_Flag = 0;
    }
    else if (HMI_Res == 17 && Res_Flag == 1)
    { // LED1
        LED1 = !LED1;
        Res_Flag = 0;
    }
    else if (HMI_Res == 18 && Res_Flag == 1)
    { // BEEP
        BEEP = !BEEP;
        Res_Flag = 0;
    }

    /********************页面6ROS控制界面*******************/
    else if (HMI_Res == 32 && Res_Flag == 1)
    { // mode_choose改变
        mode_choose = !mode_choose;
        Res_Flag = 0;
    }
    else if (HMI_Res == 33 && Res_Flag == 1)
    {
        if (Bluetooth_Speed_Level < BLUETOOTH_SPEED_LEVEL_MAX)
            Bluetooth_Speed_Level++;
        Res_Flag = 0;
    }
    else if (HMI_Res == 34 && Res_Flag == 1)
    {
        if (Bluetooth_Speed_Level > 0)
            Bluetooth_Speed_Level--;
        Res_Flag = 0;
    }
    else if (HMI_Res == 35 && Res_Flag == 1)
    { // MEC->AKC or AKC->MEC
        Movement_choose = !Movement_choose;
        Res_Flag = 0;
    }
    /********************页面7数据显示******************/
    else if (HMI_Res == 7 && HMI_DATA_flag == 1)
    {
        HMI_Cell_Con("n0", "val", Move_X_Show);
        HMI_Cell_Con("n1", "val", Move_Y_Show);
        HMI_Cell_Con("n2", "val", Move_Z_Show);
    }

    /********************页面8：WS2812 灯光控制********************/

    else if (HMI_Res == 48 && Res_Flag == 1)
    {
        ws2812_color = 0;
        Res_Flag = 0;
    }
    else if (HMI_Res == 49 && Res_Flag == 1)
    {
        ws2812_color = 1;
        Res_Flag = 0;
    }
    else if (HMI_Res == 50 && Res_Flag == 1)
    {
        ws2812_color = 2;
        Res_Flag = 0;
    }
    else if (HMI_Res == 51 && Res_Flag == 1)
    {
        ws2812_color = 3;
        Res_Flag = 0;
    }
    else if (HMI_Res == 52 && Res_Flag == 1)
    {
        ws2812_color = 4;
        Res_Flag = 0;
    }
    else if (HMI_Res == 53 && Res_Flag == 1)
    {
        ws2812_color = 5;
        Res_Flag = 0;
    }
    else if (HMI_Res == 54 && Res_Flag == 1)
    {
        ws2812_color = 6;
        Res_Flag = 0;
    }
    else if (HMI_Res == 55 && Res_Flag == 1)
    {
        ws2812_color = 7;
        Res_Flag = 0;
    }
    else if (HMI_Res == 56 && Res_Flag == 1)
    {
        ws2812_mode = !ws2812_mode;
        Res_Flag = 0;
    }
}

/**************************************************************************
函数功能：绝对值函数
入口参数：int
返回  值：unsigned int
**************************************************************************/
int myabs(int a)
{
    int temp;
    if (a < 0)
        temp = -a;
    else
        temp = a;
    return temp;
}

/**************************************************************************
函数功能：限幅四路 PWM，并根据符号设置各电机方向。
入口参数：四路带符号 PWM，范围最终限制在 ±MOTOR_PWM_LIMIT。
返回值  ：无。
**************************************************************************/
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

    // A 电机方向与占空比
    if (motor_a < 0)
        AIN2 = 0, AIN1 = 1;
    else
        AIN2 = 1, AIN1 = 0;
    PWMA = myabs(motor_a);

    // B 电机方向与占空比
    if (motor_b < 0)
        BIN2 = 0, BIN1 = 1;
    else
        BIN2 = 1, BIN1 = 0;
    PWMB = myabs(motor_b);

    // C 电机安装方向与 A/B 相反，因此方向判断符号相反
    if (motor_c > 0)
        CIN2 = 0, CIN1 = 1;
    else
        CIN2 = 1, CIN1 = 0;
    PWMC = myabs(motor_c);

    // D 电机安装方向与 A/B 相反，因此方向判断符号相反
    if (motor_d > 0)
        DIN2 = 0, DIN1 = 1;
    else
        DIN2 = 1, DIN1 = 0;
    PWMD = myabs(motor_d);
}

/**************************************************************************
函数功能：蓝牙指令控制小车麦克纳姆轮移动
入口参数：无
返回  值：无
**************************************************************************/
void Bluetooth_Mec_transform(void)
{
    float speed_mps = Bluetooth_LinearSpeedMmps() / 1000.0f;
    float vx_mps = 0.0f;
    float vy_mps = 0.0f;
    float wz_radps = 0.0f;
    u8 command = Usart1_control_flag;
    u8 translation_command = 0;

    switch (command)
    {
    case 1: /* A：前进 */
        vx_mps = speed_mps;
        translation_command = 1;
        break;

    case 2: /* B：右前方 */
        vx_mps = 0.5f * speed_mps;
        vy_mps = 0.5f * speed_mps;
        translation_command = 1;
        break;

    case 3: /* C：右移 */
        vy_mps = speed_mps;
        translation_command = 1;
        break;

    case 4: /* D：右后方 */
        vx_mps = -0.5f * speed_mps;
        vy_mps = 0.5f * speed_mps;
        translation_command = 1;
        break;

    case 5: /* E：后退 */
        vx_mps = -speed_mps;
        translation_command = 1;
        break;

    case 6: /* F：左后方 */
        vx_mps = -0.5f * speed_mps;
        vy_mps = -0.5f * speed_mps;
        translation_command = 1;
        break;

    case 7: /* G：左移 */
        vy_mps = -speed_mps;
        translation_command = 1;
        break;

    case 8: /* H：左前方 */
        vx_mps = 0.5f * speed_mps;
        vy_mps = -0.5f * speed_mps;
        translation_command = 1;
        break;

    case 9: /* I：手动左转 */
        wz_radps = Bluetooth_TurnSpeedRadps();
        break;

    case 10: /* J：手动右转 */
        wz_radps = -Bluetooth_TurnSpeedRadps();
        break;

    default: /* 停车或无效指令 */
        break;
    }

    if (translation_command)
    {
        wz_radps = Remote_Heading_Correction();
    }
    else
    {
        /* 停车或手动转向时更新下一次平移的参考航向。 */
        Remote_Heading_Reset();
    }

    Drive_Motor(vx_mps, vy_mps, wz_radps);
}

/**************************************************************************
函数功能：蓝牙指令模拟小车阿克曼移动
入口参数：无
返回  值：无
**************************************************************************/
void Bluetooth_Akm_transform(void)
{
    float speed_mps = Bluetooth_LinearSpeedMmps() / 1000.0f;
    float turn_radps = Bluetooth_TurnSpeedRadps();

    switch (Usart1_control_flag)
    {
    case 1:
        Drive_Motor(speed_mps, 0.0f, 0.0f);
        break;
    case 3:
        Drive_Motor(0.0f, 0.0f, -turn_radps);
        break;
    case 5:
        Drive_Motor(-speed_mps, 0.0f, 0.0f);
        break;
    case 7:
        Drive_Motor(0.0f, 0.0f, turn_radps);
        break;
    default:
        Drive_Motor(0.0f, 0.0f, 0.0f);
        break;
    }
}

/**************************************************************************
函数功能：增量式PI控制器
入口参数：编码器测量值(实际速度)，目标速度
返回  值：电机PWM
根据增量式离散PID公式
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
e(k)代表本次偏差
e(k-1)代表上一次的偏差  以此类推
pwm代表增量输出
在我们的速度控制闭环系统里面，只使用PI控制
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)
**************************************************************************/
int Incremental_PI_A(float Encoder, float Target)
{
    static float Bias, Pwm, Last_bias;
    if ((Target > -0.01f) && (Target < 0.01f))
    {
        Bias = Pwm = Last_bias = 0.0f;
        return 0;
    }
    Bias = Target - Encoder; // 当前速度偏差
    Bias *= 0.5f;            // 适配 TIM12 编码器计数翻倍，保持实际 PI 增益不变
    Pwm += Velocity_KP * (Bias - Last_bias) + Velocity_KI * Bias;
    if (Pwm > MOTOR_PWM_LIMIT)
        Pwm = MOTOR_PWM_LIMIT;
    if (Pwm < -MOTOR_PWM_LIMIT)
        Pwm = -MOTOR_PWM_LIMIT;
    Last_bias = Bias; // 保存上一次偏差
    return Pwm;
}
int Incremental_PI_B(float Encoder, float Target)
{
    static float Bias, Pwm, Last_bias;
    if ((Target > -0.01f) && (Target < 0.01f))
    {
        Bias = Pwm = Last_bias = 0.0f;
        return 0;
    }
    Bias = Target - Encoder; // 当前速度偏差
    Bias *= 0.5f;            // 适配 TIM12 编码器计数翻倍，保持实际 PI 增益不变
    Pwm += Velocity_KP * (Bias - Last_bias) + Velocity_KI * Bias;
    if (Pwm > MOTOR_PWM_LIMIT)
        Pwm = MOTOR_PWM_LIMIT;
    if (Pwm < -MOTOR_PWM_LIMIT)
        Pwm = -MOTOR_PWM_LIMIT;
    Last_bias = Bias; // 保存上一次偏差
    return Pwm;
}
int Incremental_PI_C(float Encoder, float Target)
{
    static float Bias, Pwm, Last_bias;
    if ((Target > -0.01f) && (Target < 0.01f))
    {
        Bias = Pwm = Last_bias = 0.0f;
        return 0;
    }
    Bias = Target - Encoder; // 当前速度偏差
    Bias *= 0.5f;            // 适配 TIM12 编码器计数翻倍，保持实际 PI 增益不变
    Pwm += Velocity_KP * (Bias - Last_bias) + Velocity_KI * Bias;
    if (Pwm > MOTOR_PWM_LIMIT)
        Pwm = MOTOR_PWM_LIMIT;
    if (Pwm < -MOTOR_PWM_LIMIT)
        Pwm = -MOTOR_PWM_LIMIT;
    Last_bias = Bias; // 保存上一次偏差
    return Pwm;
}
int Incremental_PI_D(float Encoder, float Target)
{
    static float Bias, Pwm, Last_bias;
    if ((Target > -0.01f) && (Target < 0.01f))
    {
        Bias = Pwm = Last_bias = 0.0f;
        return 0;
    }
    Bias = Target - Encoder; // 当前速度偏差
    Bias *= 0.5f;            // 适配 TIM12 编码器计数翻倍，保持实际 PI 增益不变
    Pwm += Velocity_KP * (Bias - Last_bias) + Velocity_KI * Bias;
    if (Pwm > MOTOR_PWM_LIMIT)
        Pwm = MOTOR_PWM_LIMIT;
    if (Pwm < -MOTOR_PWM_LIMIT)
        Pwm = -MOTOR_PWM_LIMIT;
    Last_bias = Bias; // 保存上一次偏差
    return Pwm;
}

/**************************************************************************
函数功能：获取角度 三种算法经过我们的调校，都非常理想
入口参数：获取角度的算法 1：DMP  2：卡尔曼 3：互补滤波
返回  值：无
**************************************************************************/
void Get_Angle(void)
{
    float Accel_X, Accel_Y, Accel_Z, Accel_Angle, Gyro_X, Gyro_Y, Gyro_Z;

    Gyro_X = icm_gyro_x;
    Gyro_Y = icm_gyro_y;
    Gyro_Z = icm_gyro_z;
    Accel_X = icm_acc_x;
    Accel_Y = icm_acc_y;
    Accel_Z = icm_acc_z;

    if (Gyro_X > 32768)
        Gyro_X -= 65536; // 数据类型转换  也可通过short强制类型转换
    if (Gyro_Y > 32768)
        Gyro_Y -= 65536; // 数据类型转换
    if (Gyro_Z > 32768)
        Gyro_Z -= 65536; // 数据类型转换
    if (Accel_X > 32768)
        Accel_X -= 65536; // 数据类型转换
    if (Accel_Y > 32768)
        Accel_Y -= 65536; // 数据类型转换
    if (Accel_Z > 32768)
        Accel_Z -= 65536; // 数据类型转换

    Gyro_Balance = Gyro_X;                            // 更新平衡角速度
    Accel_Angle = atan2(Accel_Y, Accel_Z) * 180 / PI; // 计算倾角
    Gyro_X = Gyro_X / 131.0f;                         // 陀螺仪量程转换
    Kalman_Filter(Accel_Angle, Gyro_X);               // 卡尔曼滤波
    Angle_Balance_X = angle;                          // 更新平衡倾角
    Gyro_Turn = Gyro_Z;                               // 更新转向角速度
    Acceleration_Z = Accel_Z;                         // 更新Z轴加速度计

    // Yijielvbo(Accel_Angle,Gyro_X);    										 //互补滤波
    // Angle_Balance_X=angle;                                 //更新平衡倾角
}
/* 对三轴目标速度做固定步长斜坡限制，避免目标值突变。 */
void Smooth_control(float vx, float vy, float vz)
{
    static float Vx_Dis, Vy_Dis, Vz_Dis;
    float step = 0.4;
    Vx_Dis = smooth_control.VX - vx;
    Vy_Dis = smooth_control.VY - vy;
    Vz_Dis = smooth_control.VZ - vz;

    if (Vx_Dis > 0.2f)
        smooth_control.VX -= step;
    else if (Vx_Dis < -0.2f)
        smooth_control.VX += step;
    if (Vy_Dis > 0.2f)
        smooth_control.VY -= step;
    else if (Vy_Dis < -0.2f)
        smooth_control.VY += step;
    if (Vz_Dis > 0.2f)
        smooth_control.VZ -= step;
    else if (Vz_Dis < -0.2f)
        smooth_control.VZ += step;
}
/* 麦克纳姆轮逆运动学：输入单位为 m/s、m/s、rad/s，输出四轮目标计数。 */
void Drive_Motor(float vx_mps, float vy_mps, float wz_radps)
{
    float rotation_radius_m;

    float wheel_a_mps;
    float wheel_b_mps;
    float wheel_c_mps;
    float wheel_d_mps;

    /*
     * 实车标定。
     */
    vx_mps *= VX_CALIBRATION;
    vy_mps *= VY_CALIBRATION;
    wz_radps *= VZ_CALIBRATION;
    /*
     * 麦克纳姆轮旋转运动的等效半径。
     *
     * MEC_axlespacing：
     *   底盘中心到前轮轴或后轮轴的距离，单位 m。
     *
     * MEC_wheelspacing：
     *   底盘中心到左轮或右轮的距离，单位 m。
     */
    rotation_radius_m = MEC_axlespacing + MEC_wheelspacing;
    /*
     * 麦克纳姆轮逆运动学。
     *
     * vx、vy 的单位是 m/s。
     *
     * wz × radius：
     * rad/s × m = m/s
     *
     * 所以四个结果全部是轮子轮缘线速度 m/s。
     *
     * 以下正负号保持原项目不变。
     */
    wheel_a_mps = +vx_mps + vy_mps + wz_radps * rotation_radius_m;
    wheel_b_mps = +vx_mps - vy_mps - wz_radps * rotation_radius_m;
    wheel_c_mps = +vx_mps - vy_mps + wz_radps * rotation_radius_m;
    wheel_d_mps = +vx_mps + vy_mps - wz_radps * rotation_radius_m;
    /*
     * 将四个轮子的 m/s 统一转换成：
     *
     * count / 5 ms
     *
     * 这样 Target 与 Read_Encoder() 的返回单位一致。
     */
    MOTOR_A.Target = wheel_a_mps * MPS_TO_ENCODER_PER_PERIOD;
    MOTOR_B.Target = wheel_b_mps * MPS_TO_ENCODER_PER_PERIOD;
    MOTOR_C.Target = wheel_c_mps * MPS_TO_ENCODER_PER_PERIOD;
    MOTOR_D.Target = wheel_d_mps * MPS_TO_ENCODER_PER_PERIOD;
    /*
     * 速度闭环。
     *
     * B、D 的目标取反保留自原项目，
     * 用于适配当前电机安装方向和编码器方向。
     */
    MOTOR_A.Motor_Pwm = Incremental_PI_A(MOTOR_A.Encoder, -MOTOR_A.Target);
    MOTOR_B.Motor_Pwm = Incremental_PI_B(MOTOR_B.Encoder, -MOTOR_B.Target);
    MOTOR_C.Motor_Pwm = Incremental_PI_C(MOTOR_C.Encoder, MOTOR_C.Target);
    MOTOR_D.Motor_Pwm = Incremental_PI_D(MOTOR_D.Encoder, MOTOR_D.Target);
}
