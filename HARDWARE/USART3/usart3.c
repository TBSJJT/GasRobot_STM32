/*
 * 文件：usart3.c
 * 作用：接收 ROS2 速度命令，并发送轮速、IMU 原始量和姿态航向遥测帧。
 */

#include "usart3.h"

SEND_DATA Send_Data;
RECEIVE_DATA Receive_Data;

static volatile short ros_command_x_mmps;
static volatile short ros_command_y_mmps;
static volatile short ros_command_z_mradps;
static volatile u32 ros_command_sequence;

/* 解析协议中的大端有符号整数，返回 int16。 */
static short Unpack_I16BE(const u8 *src)
{
    /* 协议中的 16 位有符号数均采用高字节在前。 */
    u16 raw = ((u16)src[0] << 8) | src[1];
    return (short)raw;
}

static void Pack_I16BE(u8 *dst, short value)
{
    u16 raw = (u16)value;
    dst[0] = (u8)(raw >> 8);
    dst[1] = (u8)raw;
}

static short Clamp_Command(short value, short limit)
{
    if (value > limit)
        return limit;
    if (value < -limit)
        return -limit;
    return value;
}

static short Clamp_FloatToI16(float value)
{
    if (value > 32767.0f)
        return 32767;
    if (value < -32768.0f)
        return -32768;
    return (short)value;
}

static short Yaw_ToCentidegrees(float yaw_deg)
{
    /*
     * Mahony 解算的 Yaw 范围为 [-180°, 180°]。
     * 这里仍执行归一化，防止后续姿态算法调整后输出超出协议范围。
     */
    while (yaw_deg > 180.0f)
        yaw_deg -= 360.0f;
    while (yaw_deg < -180.0f)
        yaw_deg += 360.0f;

    /* 使用0.01°整数传输，并对正负数执行对称四舍五入。 */
    if (yaw_deg >= 0.0f)
        return Clamp_FloatToI16(yaw_deg * 100.0f + 0.5f);
    return Clamp_FloatToI16(yaw_deg * 100.0f - 0.5f);
}

void uart3_init(u32 bound)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef nvic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource8, GPIO_AF_USART3);
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource9, GPIO_AF_USART3);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOD, &gpio);

    USART_StructInit(&usart);
    usart.USART_BaudRate = bound;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &usart);
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART3, ENABLE);

    nvic.NVIC_IRQChannel = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
}

void USART3_IRQHandler(void)
{
    static u8 count;
    u8 byte;
    u8 checksum = 0;
    u8 i;
    short x, y, z;

    if (USART_GetITStatus(USART3, USART_IT_RXNE) == RESET)
        return;
    byte = (u8)USART_ReceiveData(USART3);

    /* 接收帧：帧头 + X/Y/Z 三个 int16 + 校验和 + 帧尾，共 9 字节。 */
    if (count == 0)
    {
        if (byte != FRAME_HEADER)
            return;
        Receive_Data.buffer[count++] = byte;
        return;
    }

    Receive_Data.buffer[count++] = byte;
    if (count < RECEIVE_DATA_SIZE)
        return;
    count = 0;

    if (Receive_Data.buffer[8] != FRAME_TAIL)
        return;
    for (i = 1; i <= 6; i++)
        checksum += Receive_Data.buffer[i];
    if (checksum != Receive_Data.buffer[7])
        return;

    x = Clamp_Command(Unpack_I16BE(&Receive_Data.buffer[1]), ROS_LINEAR_MAX_MMPS);
    y = Clamp_Command(Unpack_I16BE(&Receive_Data.buffer[3]), ROS_LINEAR_MAX_MMPS);
    z = Clamp_Command(Unpack_I16BE(&Receive_Data.buffer[5]), ROS_ANGULAR_MAX_MRADPS);

    Move_X = x;
    Move_Y = y;
    Move_Z = z;
    ros_command_x_mmps = x;
    ros_command_y_mmps = y;
    ros_command_z_mradps = z;
    ros_command_sequence++;
}

void ROS_Command_GetSnapshot(short *x_mmps, short *y_mmps, short *z_mradps, u32 *sequence)
{
    u32 primask = __get_PRIMASK();

    /* 临界区保证主循环读到同一条完整命令，而不是中断更新一半的数据。 */
    __disable_irq();
    *x_mmps = ros_command_x_mmps;
    *y_mmps = ros_command_y_mmps;
    *z_mradps = ros_command_z_mradps;
    *sequence = ros_command_sequence;
    __set_PRIMASK(primask);
}

void Data_transition(void)
{
    int encoder_a, encoder_b, encoder_c, encoder_d;
    float ea, eb, ec, ed;
    float count_to_mps;
    short vx_mmps, vy_mmps, wz_mradps;
    short acc_x, acc_y, acc_z;
    short gyro_x, gyro_y, gyro_z;
    u32 primask;
    u8 checksum = 0;
    u8 i;

    primask = __get_PRIMASK();
    __disable_irq();
    encoder_a = MOTOR_A.Encoder;
    encoder_b = MOTOR_B.Encoder;
    encoder_c = MOTOR_C.Encoder;
    encoder_d = MOTOR_D.Encoder;
    __set_PRIMASK(primask);

    ea = -(float)encoder_a;
    eb = -(float)encoder_b;
    ec = (float)encoder_c;
    ed = (float)encoder_d;
    count_to_mps = 1.0f / (ENCODER_COUNTS_PER_METER * MOTOR_CONTROL_PERIOD_S);

    vx_mmps = Clamp_FloatToI16((ea + eb + ec + ed) * 250.0f * count_to_mps);
    vy_mmps = Clamp_FloatToI16(-(ea - eb - ec + ed) * 250.0f * count_to_mps);
    wz_mradps = Clamp_FloatToI16((ea - eb + ec - ed) * 250.0f * count_to_mps /
                                 (MEC_axlespacing + MEC_wheelspacing));

    /* 映射到底盘坐标：X/Y反向，Z保持；陀螺仪先扣除零偏。 */
    acc_x = (short)-icm_acc_x;
    acc_y = (short)-icm_acc_y;
    acc_z = icm_acc_z;
    /* 发送在线校正角速度；ZARU 生效时三轴严格输出零。 */
    gyro_x = Clamp_FloatToI16(-Gyro_x * 131.0f);
    gyro_y = Clamp_FloatToI16(-Gyro_y * 131.0f);
    gyro_z = Clamp_FloatToI16(Gyro_z * 131.0f);

    /*
     * 遥测帧：帧头 + 轮速/加速度/角速度各三轴 + 绝对 Yaw + 校验和 + 帧尾，
     * 共 23 字节。Yaw 直接取下位机已积分的姿态角，ROS 端不再重复积分。
     */
    Send_Data.buffer[0] = FRAME_HEADER;
    Pack_I16BE(&Send_Data.buffer[1], vx_mmps);
    Pack_I16BE(&Send_Data.buffer[3], vy_mmps);
    Pack_I16BE(&Send_Data.buffer[5], wz_mradps);
    Pack_I16BE(&Send_Data.buffer[7], acc_x);
    Pack_I16BE(&Send_Data.buffer[9], acc_y);
    Pack_I16BE(&Send_Data.buffer[11], acc_z);
    Pack_I16BE(&Send_Data.buffer[13], gyro_x);
    Pack_I16BE(&Send_Data.buffer[15], gyro_y);
    Pack_I16BE(&Send_Data.buffer[17], gyro_z);
    Pack_I16BE(&Send_Data.buffer[19], Yaw_ToCentidegrees(Yaw));
    for (i = 1; i <= 20; i++)
        checksum += Send_Data.buffer[i];
    Send_Data.buffer[21] = checksum;
    Send_Data.buffer[22] = FRAME_TAIL;

    Move_X_Show = vx_mmps;
    Move_Y_Show = vy_mmps;
    Move_Z_Show = wz_mradps;
}

void USART3_SEND(void)
{
    u8 i;
    for (i = 0; i < SEND_DATA_SIZE; i++)
    {
        USART_SendData(USART3, Send_Data.buffer[i]);
        while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET)
        {
        }
    }
}
