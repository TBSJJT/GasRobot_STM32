/*
 * 文件：main.c
 * 作用：四驱橡胶轮底盘硬实时主控固件（STM32F407）。
 * 调度：
 *   - TIM7 1 kHz 中断内每 5 ms (200 Hz) 执行四轮编码器采样与带死区补偿的增量式 PI 速度闭环（支持 ROS2 协议 v2 与蓝牙遥控双模式）；
 *   - 主循环每 10 ms (100 Hz) 同拍执行 ICM20602 读取、零偏卡尔曼 + Mahony 姿态解算与协议 v2 54B 遥测帧入队；
 *   - 主循环每 100 ms (10 Hz) 更新电池 ADC 与 OLED 状态页；
 *   - WS2812 驱动保留在工程中，默认不初始化（ws2812_enabled = 0），需要灯光时置 1 并开启 WS2812b_Configuration() 即可。
 */

#include "sys.h"

/* 四轮累计编码器计数 */
volatile long int Encoder_Left_Front;
volatile long int Encoder_Left_Back;
volatile long int Encoder_Right_Front;
volatile long int Encoder_Right_Back;
u32 calib_sample_count;

/* 四轮速度环 PI 增益（2026-12-16 按 fwd02 辨识电机模型 tau=175ms 整定，将起步超调从 ~40% 压至 <4%） */
float Velocity_KP = 200.0f;
float Velocity_KI = 12.0f;

/* 控制模式（默认 1 = ROS2 控制；按板载按键或蓝牙可切换 0 = 蓝牙差速遥控） */
volatile u8 mode_choose = 1U;
volatile u8 Bluetooth_Speed_Level = 1U;
float Yaw_Kp = 1.2f;
float Yaw_Kd = 0.08f;
float Yaw_set = 0.0f;

/* OLED 显示与 WS2812 状态量 */
volatile u8 active_cmd_mode = ROS_CMD_MODE_TWIST;
short display_vx_mmps;
short display_wz_mradps;
int time_show_main;
u8 ws2812_enabled = 0U; /* 默认不初始化 WS2812，保留代码随时可启用 */
u8 ws2812_color = 0U;
u8 ws2812_mode = 0U;

/* 前台任务节拍标志与 1 ms 硬件系统时钟 */
volatile u8 task_flag_10ms, task_flag_100ms;
volatile u32 system_time_ms;
volatile u32 imu_timing_fault_count;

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
    u32 last_imu_time_ms = 0U;
    u32 current_imu_time_ms;
    u32 elapsed_imu_time_ms;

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

    /* 上电静止校准 ICM20602 陀螺仪零偏 */
    icm20602_init_simspi();
    icm20602_gyro_calibrate();
    IMU_BiasKalman_Init(icm_gyro_bias_x, icm_gyro_bias_y, icm_gyro_bias_z, icm_temperature_c);

    /* USART1: 蓝牙遥控 (9600)；USART3: RK3588 ROS2 协议 v2 (230400) */
    uart1_init(9600);
    uart3_init(USART3_BAUDRATE);

    /* WS2812 保留但不默认初始化；如需启用将 ws2812_enabled 设为 1U */
    if (ws2812_enabled)
    {
        WS2812b_Configuration();
    }

    Battery_ADC_Update();
    oled_show();
    Watchdog_Init();
    TIM7_Int_Init(10 - 1, 8400 - 1); /* 84 MHz / 8400 / 10 = 1 kHz */

    while (1)
    {
        Watchdog_Feed();

        /* 非阻塞解析 USART3 协议 v2 控制帧 */
        USART3_ProcessRx();

        /* 按键切换控制源（ROS2 <-> 蓝牙 BT）及 OLED 页面 */
        if (KEY_Scan(0))
        {
            LED0 = !LED0;
            LED1 = !LED1;
            oledshow_flage = !oledshow_flage;
            mode_choose = !mode_choose;
            ws2812_color++;
            if (ws2812_color >= 8U)
                ws2812_color = 0U;
        }

        /* 10 ms (100 Hz)：IMU 姿态更新 + 54 字节协议 v2 遥测帧同拍发送（蓝牙手驾模式下同样上传，便于手驾采集滑移真值！） */
        if (Task_Take(&task_flag_10ms))
        {
            if (ws2812_enabled)
            {
                if (ws2812_mode == 0U)
                    RGB_Breathing(Pixel_S1_NUM, ws2812_color);
                else
                    RGB_Marquee(Pixel_S1_NUM, 5, ws2812_color);
            }

            current_imu_time_ms = system_time_ms;
            if (last_imu_time_ms == 0U)
                elapsed_imu_time_ms = 10U;
            else
                elapsed_imu_time_ms = current_imu_time_ms - last_imu_time_ms;

            last_imu_time_ms = current_imu_time_ms;

            if (elapsed_imu_time_ms > 15U)
                imu_timing_fault_count++;
            if (elapsed_imu_time_ms > 50U)
                elapsed_imu_time_ms = 50U;

            IMU_Task_10ms((float)elapsed_imu_time_ms * 0.001f);
            USART3_BuildTelemetryFrame();
            (void)USART3_QueueTelemetryFrame();
        }

        /* 100 ms (10 Hz)：电池电压采样与 OLED 刷新 */
        if (Task_Take(&task_flag_100ms))
        {
            Battery_ADC_Update();
            oled_show();
            time_show_main++;
        }
    }
}
