/*
 * 文件：usart3.c
 * 作用：实现 RK3588 <-> STM32F407 纯协议 v2（230400 bps, Little-Endian, CRC-16/MODBUS）收发。
 *
 * 1. 下行控制帧（12 字节）：
 *    - Twist 帧 (0x10): AA 55 10 06 | seq(u16) | vx_mmps(i16) | wz_mradps(i16) | crc16(u16)
 *    - Wheel 帧 (0x11): AA 55 11 06 | seq(u16) | vl_mmps(i16) | vr_mmps(i16)   | crc16(u16)
 * 2. 上行 100 Hz 遥测帧（54 字节）：
 *    Offset 0..3  : AA 55 01 30
 *    Offset 4..5  : seq (u16)
 *    Offset 6..9  : t_ms (u32, system_time_ms)
 *    Offset 10..25: enc_cum[4] (i32 x 4: LF, RF, LB, RB，前进均为正)
 *    Offset 26..33: target_x100[4] (i16 x 4: 四轮目标 count/5ms × 100，前进为正)
 *    Offset 34..39: acc_raw[3] (i16 x 3: 底盘系 X前 Y左 Z上，4096 LSB/g)
 *    Offset 40..45: gyro_raw[3] (i16 x 3: 零偏校正后底盘系 X前 Y左 Z上，131 LSB/dps)
 *    Offset 46..47: yaw_cdeg (i16: 0.01 deg)
 *    Offset 48..49: vbat_mv (u16: mV)
 *    Offset 50..51: status_flags (u16: bit0=imu_calib_ok, bit1=stationary, bit2=cmd_active, bit3=wheel_mode)
 *    Offset 52..53: crc16 (CRC-16/MODBUS over 0..51)
 */

#include "usart3.h"

static u8 tx_frame_buf[V2_TELEMETRY_FRAME_SIZE];
static u8 rx_frame_buf[V2_CMD_FRAME_SIZE];

static volatile ROS_CommandSnapshot ros_cmd_state;
static volatile u8 ros_cmd_active_flag;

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
static volatile u32 usart3_rx_crc_error_count;
static u16 telemetry_seq;

#define USART3_RX_NEXT(index) ((u16)(((index) + 1U) & (USART3_RX_BUFFER_SIZE - 1U)))
#define USART3_TX_NEXT(index) ((u16)(((index) + 1U) & (USART3_TX_BUFFER_SIZE - 1U)))

u16 CRC16_Modbus(const u8 *data, u16 length)
{
    u16 crc = 0xFFFFU;
    u16 i;
    u8 bit;

    for (i = 0U; i < length; i++)
    {
        crc ^= (u16)data[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            if (crc & 0x0001U)
                crc = (u16)((crc >> 1) ^ 0xA001U);
            else
                crc = (u16)(crc >> 1);
        }
    }
    return crc;
}

static short Unpack_I16LE(const u8 *src)
{
    u16 raw = (u16)src[0] | ((u16)src[1] << 8);
    return (short)raw;
}

static u16 Unpack_U16LE(const u8 *src)
{
    return (u16)src[0] | ((u16)src[1] << 8);
}

static void Pack_U16LE(u8 *dst, u16 value)
{
    dst[0] = (u8)(value & 0xFFU);
    dst[1] = (u8)((value >> 8) & 0xFFU);
}

static void Pack_I16LE(u8 *dst, short value)
{
    Pack_U16LE(dst, (u16)value);
}

static void Pack_U32LE(u8 *dst, u32 value)
{
    dst[0] = (u8)(value & 0xFFU);
    dst[1] = (u8)((value >> 8) & 0xFFU);
    dst[2] = (u8)((value >> 16) & 0xFFU);
    dst[3] = (u8)((value >> 24) & 0xFFU);
}

static void Pack_I32LE(u8 *dst, int32_t value)
{
    Pack_U32LE(dst, (u32)value);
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
    if (value >= 0.0f)
        value += 0.5f;
    else
        value -= 0.5f;

    if (value > 32767.0f)
        return 32767;
    if (value < -32768.0f)
        return -32768;
    return (short)value;
}

static short Yaw_ToCentidegrees(float yaw_deg)
{
    while (yaw_deg > 180.0f)
        yaw_deg -= 360.0f;
    while (yaw_deg < -180.0f)
        yaw_deg += 360.0f;

    return Clamp_FloatToI16(yaw_deg * 100.0f);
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
    usart3_rx_crc_error_count = 0U;
    telemetry_seq = 0U;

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
            usart3_rx_overflow_count++;
        }
    }

    if (USART_GetITStatus(USART3, USART_IT_TXE) != RESET)
    {
        if (usart3_tx_ring.tail != usart3_tx_ring.head)
        {
            USART_SendData(USART3, usart3_tx_ring.data[usart3_tx_ring.tail]);
            usart3_tx_ring.tail = USART3_TX_NEXT(usart3_tx_ring.tail);
        }
        else
        {
            USART_ITConfig(USART3, USART_IT_TXE, DISABLE);
        }
    }
}

static u8 USART3_ReadByte(u8 *byte)
{
    if (usart3_rx_ring.head == usart3_rx_ring.tail)
        return 0U;

    *byte = usart3_rx_ring.data[usart3_rx_ring.tail];
    usart3_rx_ring.tail = USART3_RX_NEXT(usart3_rx_ring.tail);
    return 1U;
}

static u8 USART3_ResyncV2(u8 count)
{
    u8 start;
    u8 i;

    for (start = 1U; start < count; start++)
    {
        if (rx_frame_buf[start] == V2_HEAD0)
        {
            for (i = start; i < count; i++)
                rx_frame_buf[i - start] = rx_frame_buf[i];
            return (u8)(count - start);
        }
    }
    return 0U;
}

void USART3_ProcessRx(void)
{
    static u8 count;
    u8 byte;

    while (USART3_ReadByte(&byte))
    {
        if (count == 0U && byte != V2_HEAD0)
            continue;

        rx_frame_buf[count++] = byte;

        if (count == 2U && rx_frame_buf[1] != V2_HEAD1)
        {
            count = USART3_ResyncV2(count);
            continue;
        }

        if (count == 4U)
        {
            u8 ftype = rx_frame_buf[2];
            u8 flen = rx_frame_buf[3];
            if ((ftype != V2_TYPE_CMD_TWIST && ftype != V2_TYPE_CMD_WHEEL) ||
                flen != V2_CMD_PAYLOAD_LEN)
            {
                count = USART3_ResyncV2(count);
                continue;
            }
        }

        if (count < V2_CMD_FRAME_SIZE)
            continue;

        {
            u16 expected_crc = CRC16_Modbus(rx_frame_buf, V2_CMD_FRAME_SIZE - 2U);
            u16 received_crc = Unpack_U16LE(&rx_frame_buf[V2_CMD_FRAME_SIZE - 2U]);
            if (expected_crc != received_crc)
            {
                usart3_rx_crc_error_count++;
                count = USART3_ResyncV2(count);
                continue;
            }

            if (rx_frame_buf[2] == V2_TYPE_CMD_TWIST)
            {
                short vx = Clamp_Command(Unpack_I16LE(&rx_frame_buf[6]), ROS_LINEAR_MAX_MMPS);
                short wz = Clamp_Command(Unpack_I16LE(&rx_frame_buf[8]), ROS_ANGULAR_MAX_MRADPS);
                u32 primask = __get_PRIMASK();
                __disable_irq();
                ros_cmd_state.mode = ROS_CMD_MODE_TWIST;
                ros_cmd_state.vx_mmps = vx;
                ros_cmd_state.wz_mradps = wz;
                ros_cmd_state.sequence++;
                __set_PRIMASK(primask);
            }
            else
            {
                short vl = Clamp_Command(Unpack_I16LE(&rx_frame_buf[6]), ROS_LINEAR_MAX_MMPS);
                short vr = Clamp_Command(Unpack_I16LE(&rx_frame_buf[8]), ROS_LINEAR_MAX_MMPS);
                u32 primask = __get_PRIMASK();
                __disable_irq();
                ros_cmd_state.mode = ROS_CMD_MODE_WHEEL;
                ros_cmd_state.vl_mmps = vl;
                ros_cmd_state.vr_mmps = vr;
                ros_cmd_state.sequence++;
                __set_PRIMASK(primask);
            }
            count = 0U;
        }
    }
}

void ROS_Command_GetSnapshot(ROS_CommandSnapshot *out)
{
    u32 primask = __get_PRIMASK();
    __disable_irq();
    *out = ros_cmd_state;
    __set_PRIMASK(primask);
}

void USART3_SetCmdActiveFlag(u8 active)
{
    ros_cmd_active_flag = active;
}

void USART3_BuildTelemetryFrame(void)
{
    u32 t_ms_snap;
    int32_t cum_lf, cum_rf, cum_lb, cum_rb;
    float tgt_a, tgt_b, tgt_c, tgt_d;
    int encoder_a, encoder_b, encoder_c, encoder_d;
    short tgt_x100[4];
    short acc_x, acc_y, acc_z;
    short gyro_x, gyro_y, gyro_z;
    u16 vbat_mv;
    u16 flags = 0U;
    u16 crc;
    u32 primask;
    float count_to_mps;

    primask = __get_PRIMASK();
    __disable_irq();
    t_ms_snap = system_time_ms;
    cum_lf = -(int32_t)Encoder_Left_Front;
    cum_rf = -(int32_t)Encoder_Right_Front;
    cum_lb = (int32_t)Encoder_Left_Back;
    cum_rb = (int32_t)Encoder_Right_Back;

    tgt_a = MOTOR_A.Target;
    tgt_b = MOTOR_B.Target;
    tgt_c = MOTOR_C.Target;
    tgt_d = MOTOR_D.Target;

    encoder_a = MOTOR_A.Encoder;
    encoder_b = MOTOR_B.Encoder;
    encoder_c = MOTOR_C.Encoder;
    encoder_d = MOTOR_D.Encoder;
    __set_PRIMASK(primask);

    tgt_x100[0] = Clamp_FloatToI16(tgt_a * 100.0f);
    tgt_x100[1] = Clamp_FloatToI16(tgt_b * 100.0f);
    tgt_x100[2] = Clamp_FloatToI16(tgt_c * 100.0f);
    tgt_x100[3] = Clamp_FloatToI16(tgt_d * 100.0f);

    acc_x = (short)(-icm_acc_x);
    acc_y = (short)(-icm_acc_y);
    acc_z = icm_acc_z;

    gyro_x = Clamp_FloatToI16(-Gyro_x * 131.0f);
    gyro_y = Clamp_FloatToI16(-Gyro_y * 131.0f);
    gyro_z = Clamp_FloatToI16(Gyro_z * 131.0f);

    vbat_mv = Battery_GetVoltageMv();

    if (icm_gyro_calibration_ok)
        flags |= (1U << 0);
    if (IMU_BiasKalman_IsStationary())
        flags |= (1U << 1);
    if (ros_cmd_active_flag)
        flags |= (1U << 2);
    if (ros_cmd_state.mode == ROS_CMD_MODE_WHEEL)
        flags |= (1U << 3);

    tx_frame_buf[0] = V2_HEAD0;
    tx_frame_buf[1] = V2_HEAD1;
    tx_frame_buf[2] = V2_TYPE_TELEMETRY;
    tx_frame_buf[3] = V2_TELEMETRY_PAYLOAD_LEN;

    Pack_U16LE(&tx_frame_buf[4], telemetry_seq++);
    Pack_U32LE(&tx_frame_buf[6], t_ms_snap);

    Pack_I32LE(&tx_frame_buf[10], cum_lf);
    Pack_I32LE(&tx_frame_buf[14], cum_rf);
    Pack_I32LE(&tx_frame_buf[18], cum_lb);
    Pack_I32LE(&tx_frame_buf[22], cum_rb);

    Pack_I16LE(&tx_frame_buf[26], tgt_x100[0]);
    Pack_I16LE(&tx_frame_buf[28], tgt_x100[1]);
    Pack_I16LE(&tx_frame_buf[30], tgt_x100[2]);
    Pack_I16LE(&tx_frame_buf[32], tgt_x100[3]);

    Pack_I16LE(&tx_frame_buf[34], acc_x);
    Pack_I16LE(&tx_frame_buf[36], acc_y);
    Pack_I16LE(&tx_frame_buf[38], acc_z);

    Pack_I16LE(&tx_frame_buf[40], gyro_x);
    Pack_I16LE(&tx_frame_buf[42], gyro_y);
    Pack_I16LE(&tx_frame_buf[44], gyro_z);

    Pack_I16LE(&tx_frame_buf[46], Yaw_ToCentidegrees(Yaw));
    Pack_U16LE(&tx_frame_buf[48], vbat_mv);
    Pack_U16LE(&tx_frame_buf[50], flags);

    crc = CRC16_Modbus(tx_frame_buf, 52U);
    Pack_U16LE(&tx_frame_buf[52], crc);

    count_to_mps = 1.0f / (ENCODER_COUNTS_PER_METER * MOTOR_CONTROL_PERIOD_S);
    {
        float v_lf = -(float)encoder_a * count_to_mps;
        float v_rf = -(float)encoder_b * count_to_mps;
        float v_lb = (float)encoder_c * count_to_mps;
        float v_rb = (float)encoder_d * count_to_mps;
        float v_left = 0.5f * (v_lf + v_lb);
        float v_right = 0.5f * (v_rf + v_rb);
        display_vx_mmps = Clamp_FloatToI16(0.5f * (v_left + v_right) * 1000.0f);
        display_wz_mradps =
            Clamp_FloatToI16(((v_right - v_left) / (2.0f * SKID_EFF_HALF_TRACK_M)) * 1000.0f);
    }
}

u8 USART3_QueueTelemetryFrame(void)
{
    u16 used;
    u16 free_length;
    u16 head;
    u8 i;
    u32 primask = __get_PRIMASK();

    __disable_irq();
    head = usart3_tx_ring.head;
    used = (u16)((head - usart3_tx_ring.tail) & (USART3_TX_BUFFER_SIZE - 1U));
    free_length = (u16)(USART3_TX_BUFFER_SIZE - 1U - used);

    if (free_length < V2_TELEMETRY_FRAME_SIZE)
    {
        usart3_tx_overflow_count++;
        __set_PRIMASK(primask);
        return 0U;
    }

    for (i = 0U; i < V2_TELEMETRY_FRAME_SIZE; i++)
    {
        usart3_tx_ring.data[head] = tx_frame_buf[i];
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

u32 USART3_GetRxCrcErrorCount(void)
{
    return usart3_rx_crc_error_count;
}
