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

/*
 * USART3收发环形缓冲区。
 * RX：中断写head，主循环读tail。
 * TX：主循环写head，中断读tail。
 */
typedef struct
{
    u8 data[USART3_RX_BUFFER_SIZE];
    volatile u16 head;
    volatile u16 tail;
} USART3_RX_RING;

typedef struct
{
    u8 data[USART3_TX_BUFFER_SIZE];
    volatile u16 head;
    volatile u16 tail;
} USART3_TX_RING;

static USART3_RX_RING usart3_rx_ring;
static USART3_TX_RING usart3_tx_ring;
static volatile u32 usart3_rx_overflow_count;
static volatile u32 usart3_tx_overflow_count;

#define USART3_RX_NEXT(index) ((u16)(((index) + 1U) & (USART3_RX_BUFFER_SIZE - 1U)))
#define USART3_TX_NEXT(index) ((u16)(((index) + 1U) & (USART3_TX_BUFFER_SIZE - 1U)))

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
    usart3_rx_ring.head = 0U;
    usart3_rx_ring.tail = 0U;
    usart3_tx_ring.head = 0U;
    usart3_tx_ring.tail = 0U;
    usart3_rx_overflow_count = 0U;
    usart3_tx_overflow_count = 0U;
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART3, USART_IT_TXE, DISABLE);
    USART_Cmd(USART3, ENABLE);

    nvic.NVIC_IRQChannel = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
}

void USART3_IRQHandler(void)
{
    /* RXNE中断只搬运一个接收字节，不在中断中解析协议。 */
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        u8 byte = (u8)USART_ReceiveData(USART3);
        u16 next = USART3_RX_NEXT(usart3_rx_ring.head);

        if (next != usart3_rx_ring.tail)
        {
            usart3_rx_ring.data[usart3_rx_ring.head] = byte;
            usart3_rx_ring.head = next;
        }
        else
        {
            /* 缓冲区满时保留旧数据并丢弃新字节，便于诊断上层处理不及时。 */
            usart3_rx_overflow_count++;
        }
    }

    /* TXE中断从发送环形缓冲区取一个字节交给USART硬件。 */
    if (USART_GetITStatus(USART3, USART_IT_TXE) != RESET)
    {
        if (usart3_tx_ring.tail != usart3_tx_ring.head)
        {
            USART_SendData(USART3, usart3_tx_ring.data[usart3_tx_ring.tail]);
            usart3_tx_ring.tail = USART3_TX_NEXT(usart3_tx_ring.tail);
        }
        else
        {
            /* 缓冲区为空后必须关闭TXE中断，避免持续进入空中断。 */
            USART_ITConfig(USART3, USART_IT_TXE, DISABLE);
        }
    }
}

/* 从接收环形缓冲区读取一个字节；无数据时立即返回。 */
static u8 USART3_ReadByte(u8 *byte)
{
    if (usart3_rx_ring.head == usart3_rx_ring.tail)
        return 0U;

    *byte = usart3_rx_ring.data[usart3_rx_ring.tail];
    usart3_rx_ring.tail = USART3_RX_NEXT(usart3_rx_ring.tail);
    return 1U;
}

/*
 * 在无效候选帧中寻找下一个帧头，并保留其后的已接收字节。
 * 这样遇到噪声或丢字节后不必再等待完整的9字节周期才能恢复同步。
 */
static u8 USART3_ResyncFrame(u8 count)
{
    u8 start;
    u8 i;

    for (start = 1U; start < count; start++)
    {
        if (Receive_Data.buffer[start] == FRAME_HEADER)
        {
            for (i = start; i < count; i++)
                Receive_Data.buffer[i - start] = Receive_Data.buffer[i];
            return (u8)(count - start);
        }
    }
    return 0U;
}

void USART3_ProcessRx(void)
{
    static u8 count;
    u8 byte;
    u8 checksum;
    u8 i;
    short x;
    short y;
    short z;
    u32 primask;

    while (USART3_ReadByte(&byte))
    {
        if (count == 0U && byte != FRAME_HEADER)
            continue;

        Receive_Data.buffer[count++] = byte;
        if (count < RECEIVE_DATA_SIZE)
            continue;

        checksum = 0U;
        for (i = 1U; i <= 6U; i++)
            checksum += Receive_Data.buffer[i];

        if (Receive_Data.buffer[8] != FRAME_TAIL || checksum != Receive_Data.buffer[7])
        {
            count = USART3_ResyncFrame(count);
            continue;
        }

        x = Clamp_Command(Unpack_I16BE(&Receive_Data.buffer[1]), ROS_LINEAR_MAX_MMPS);
        y = Clamp_Command(Unpack_I16BE(&Receive_Data.buffer[3]), ROS_LINEAR_MAX_MMPS);
        z = Clamp_Command(Unpack_I16BE(&Receive_Data.buffer[5]), ROS_ANGULAR_MAX_MRADPS);
        count = 0U;

        /* 一次性提交完整命令快照，避免电机中断读到部分更新的数据。 */
        primask = __get_PRIMASK();
        __disable_irq();
        Move_X = x;
        Move_Y = y;
        Move_Z = z;
        ros_command_x_mmps = x;
        ros_command_y_mmps = y;
        ros_command_z_mradps = z;
        ros_command_sequence++;
        __set_PRIMASK(primask);
    }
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

u8 USART3_SEND(void)
{
    u16 used;
    u16 free_length;
    u16 head;
    u8 i;
    u32 primask = __get_PRIMASK();

    /* 整帧入队：空间不足时不写入任何字节，避免产生残缺反馈帧。 */
    __disable_irq();
    head = usart3_tx_ring.head;
    used = (u16)((head - usart3_tx_ring.tail) & (USART3_TX_BUFFER_SIZE - 1U));
    free_length = (u16)(USART3_TX_BUFFER_SIZE - 1U - used);

    if (free_length < SEND_DATA_SIZE)
    {
        usart3_tx_overflow_count++;
        __set_PRIMASK(primask);
        return 0U;
    }

    for (i = 0U; i < SEND_DATA_SIZE; i++)
    {
        usart3_tx_ring.data[head] = Send_Data.buffer[i];
        head = USART3_TX_NEXT(head);
    }

    usart3_tx_ring.head = head;
    USART_ITConfig(USART3, USART_IT_TXE, ENABLE);
    __set_PRIMASK(primask);
    return 1U;
}

u32 USART3_GetRxOverflowCount(void)
{
    return usart3_rx_overflow_count;
}

u32 USART3_GetTxOverflowCount(void)
{
    return usart3_tx_overflow_count;
}
