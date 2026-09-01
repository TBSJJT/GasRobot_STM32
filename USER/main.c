/*
 * 文件：main.c
 * 作用：完成硬件初始化，并在前台循环中调度 IMU、通信和显示任务。
 * 调度：TIM7 每 1 ms 产生节拍；电机闭环在中断中运行，其余任务在主循环运行。
 */

#include "sys.h"

/* 人机界面及通信状态。 */
u8 HMI_DATA_flag, Pass_flag, Res_Flag;
u8 HMI_Res, key, rand_num, Usart_Receive_Show;
u32 MCU_Res;

/* 四轮累计编码器计数，用于里程统计和 ROS2 反馈。 */
volatile long int Encoder_Left_Front;
volatile long int Encoder_Left_Back;
volatile long int Encoder_Right_Front;
volatile long int Encoder_Right_Back;
u32 calib_sample_count;

/* 电机、控制器和遥控相关的全局参数。 */
int Motor_Left_Front, Motor_Right_Front, Motor_Left_Back, Motor_Right_Back;
int Left_Front_Dis, Left_Back_Dis, Right_Front_Dis, Right_Back_Dis;
float Velocity_KP = 90.0f;
float Velocity_KI = 40.0f;
volatile u8 Bluetooth_Speed_Level;
volatile u8 mode_choose = 1;
volatile u8 Movement_choose = 1;
float Vx, Vy, Vz;
float Angle_Balance_X, Gyro_Balance, Gyro_Turn, Acceleration_Z;
short Move_X, Move_Y, Move_Z, Move_X_Show, Move_Y_Show, Move_Z_Show;
float DataBuf_float[2];
short DataBuf_short[1];
float Yaw_Kp = 1.2f;
float Yaw_Kd = 0.08f;
float Yaw_set;
int time_show_control, time_show_main;

/* 前台任务标志和 1 ms 系统时间。 */
volatile u8 task_flag_10ms, task_flag_20ms, task_flag_100ms;
volatile u32 system_time_ms;
volatile u32 imu_timing_fault_count;
u8 ws2812_color, ws2812_mode;

extern u8 oledshow_flage;

/*
 * 原子地读取并清除任务标志。
 * 临界区很短，只用于避免主循环与 TIM7 中断同时修改同一标志。
 */
static u8 Task_Take(volatile u8 *flag)
{
    u32 primask = __get_PRIMASK();
    u8 ready;

    __disable_irq();
    ready = *flag;
    *flag = 0U;
    __set_PRIMASK(primask);

    return ready;
}

int main(void)
{
    u32 last_imu_time_ms = 0U;// 上次 IMU 任务的系统时间，单位 ms
    u32 current_imu_time_ms;// 本次 IMU 任务的系统时间，单位 ms
    u32 elapsed_imu_time_ms;// 本次 IMU 任务与上次的时间差，单位 ms

    /* 基础外设和底盘驱动初始化。 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    delay_init(168);
    LED_Init();
    KEY_Init();
    OLED_Init();
    Battery_ADC_Init();
    TB6612FNG_Motor_Init();
    TB6612FNG_PWM_Init(7199, 0);
    Encoder_Init_TIM5();
    Encoder_Init_TIM4();
    Encoder_Init_TIM3();
    Encoder_Init_TIM2();

    /* IMU 校准期间必须保持机器人完全静止。 */
    icm20602_init_simspi();
    icm20602_gyro_calibrate();
    IMU_BiasKalman_Init(icm_gyro_bias_x, icm_gyro_bias_y, icm_gyro_bias_z, icm_temperature_c);

    /* 通信、显示和系统保护最后启动。 */
    uart1_init(9600);
    uart3_init(115200);
    Battery_ADC_Update();
    oled_show();
    Watchdog_Init();
    TIM7_Int_Init(10 - 1, 8400 - 1); /* 84 MHz / 8400 / 10 = 1 kHz。 */
    //WS2812b_Configuration();// RGB灯初始化
    while (1)
    {
        Watchdog_Feed();

        /*
         * 在中断外解析USART3接收字节。
         * RXNE中断只负责将字节写入环形缓冲区，避免在中断中组帧和校验。
         */
        USART3_ProcessRx();

        /* 按键切换显示页和控制模式。 */
        if (KEY_Scan(0))
        {
            LED0 = !LED0;
            LED1 = !LED1;
            oledshow_flage = !oledshow_flage;
            mode_choose = !mode_choose;
        		ws2812_color+=1;
            if(ws2812_color==8)ws2812_color=0;
        }

        /*
         * 10 ms：读取 IMU 并更新姿态。
         * 使用实际时间差，避免主循环偶发延迟造成固定 dt 积分误差。
         */
        if (Task_Take(&task_flag_10ms))
        {
        	if(ws2812_mode==0)RGB_Breathing(Pixel_S1_NUM,ws2812_color);   //RGB_Breathing SET
			else RGB_Marquee(Pixel_S1_NUM,5,ws2812_color);                //RGB_Marquee SET(1-100Hz)

            current_imu_time_ms = system_time_ms;
            if (last_imu_time_ms == 0U)
                elapsed_imu_time_ms = 10U;
            else
                elapsed_imu_time_ms = current_imu_time_ms - last_imu_time_ms;

            last_imu_time_ms = current_imu_time_ms;

            if (elapsed_imu_time_ms > 15U)
                imu_timing_fault_count++;

            /* 防止串口断流等异常造成一次过大的四元数积分。 */
            if (elapsed_imu_time_ms > 50U)
                elapsed_imu_time_ms = 50U;

            IMU_Task_10ms((float)elapsed_imu_time_ms * 0.001f);
        }

        /* 20 ms：生成并发送底盘与 IMU 遥测帧。 */
        if (Task_Take(&task_flag_20ms))
        {
            Data_transition();
            /* 非阻塞入队，实际字节由USART3 TXE中断发送。 */
            (void)USART3_SEND();
        }

        /* 100 ms：更新电池电压和 OLED，避免显示操作阻塞实时控制。 */
        if (Task_Take(&task_flag_100ms))
        {
            Battery_ADC_Update();
            oled_show();
            time_show_main++;
        }
    }
}
