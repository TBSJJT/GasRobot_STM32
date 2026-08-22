/*
 * 文件：icm20602.c
 * 作用：软件 SPI 驱动 ICM20602，并完成同步采样和可靠启动零偏校准。

 */

#include "icm20602.h"
#include "sys.h"

int16_t icm_gyro_x, icm_gyro_y, icm_gyro_z;
int16_t icm_acc_x, icm_acc_y, icm_acc_z;
int16_t icm_temperature_raw;
float icm_temperature_c = 25.0f;

//-------------------------------------------------------------------------------------------------------------------
//  以下函数是使用软件SPI通信，相比较硬件SPI，软件SPI引脚更加灵活，可以使用任意普通IO
//-------------------------------------------------------------------------------------------------------------------

// typedef enum
//{
//   GPIO_PIN_RESET = 0,
//   GPIO_PIN_SET
// }GPIO_PinState;

#define ICM20602_SCK(x)                                                                            \
    GPIO_WriteBit(ICM20602_SCK_GPIO_Port, ICM20602_SCK_Pin, (BitAction)x) // 接模块SPC
#define ICM20602_MOSI(x)                                                                           \
    GPIO_WriteBit(ICM20602_MOSI_GPIO_Port, ICM20602_MOSI_Pin, (BitAction)x) // 接模块SDI
#define ICM20602_CSN(x)                                                                            \
    GPIO_WriteBit(ICM20602_CS_GPIO_Port, ICM20602_CS_Pin, (BitAction)x) // 接模块CS
#define ICM20602_MISO                                                                              \
    (uint8_t) GPIO_ReadInputDataBit(ICM20602_MISO_GPIO_Port, ICM20602_MISO_Pin) // 接模块SDO

float icm_gyro_bias_x = 0.0f;
float icm_gyro_bias_y = 0.0f;
float icm_gyro_bias_z = 0.0f;
uint8_t icm_gyro_calibration_ok = 0U;

#define GYRO_CALIBRATION_SAMPLES 500U  // 校准采样数
#define GYRO_CALIBRATION_MAX_ATTEMPTS 2000U// 最大采样尝试数
#define GYRO_CALIBRATION_RATE_LIMIT_RAW 131
#define GYRO_CALIBRATION_ACC_MIN_RAW 3482.0f
#define GYRO_CALIBRATION_ACC_MAX_RAW 4710.0f
#define GYRO_CALIBRATION_MAX_VARIANCE_RAW2 400.0f

void icm20602_gyro_calibrate(void)
{
    uint16_t attempt;
    uint16_t accepted = 0U;
    int64_t sum_x = 0;
    int64_t sum_y = 0;
    int64_t sum_z = 0;
    int64_t sum_x2 = 0;
    int64_t sum_y2 = 0;
    int64_t sum_z2 = 0;
    float acceleration_norm;
    float mean_x;
    float mean_y;
    float mean_z;
    float variance_x;
    float variance_y;
    float variance_z;

    /* Let the clock and MEMS element settle before measuring zero rate. */
    delay_ms(1000);

    for (attempt = 0U;
         attempt < GYRO_CALIBRATION_MAX_ATTEMPTS && accepted < GYRO_CALIBRATION_SAMPLES; attempt++)
    {
        get_icm20602_motion6_simspi();
        acceleration_norm =
            sqrtf((float)icm_acc_x * (float)icm_acc_x + (float)icm_acc_y * (float)icm_acc_y +
                  (float)icm_acc_z * (float)icm_acc_z);

        /* 仅接收近似静止样本，机器人被移动或明显振动时不参与校准。 */
        if (acceleration_norm >= GYRO_CALIBRATION_ACC_MIN_RAW &&
            acceleration_norm <= GYRO_CALIBRATION_ACC_MAX_RAW &&
            icm_gyro_x >= -GYRO_CALIBRATION_RATE_LIMIT_RAW &&
            icm_gyro_x <= GYRO_CALIBRATION_RATE_LIMIT_RAW &&
            icm_gyro_y >= -GYRO_CALIBRATION_RATE_LIMIT_RAW &&
            icm_gyro_y <= GYRO_CALIBRATION_RATE_LIMIT_RAW &&
            icm_gyro_z >= -GYRO_CALIBRATION_RATE_LIMIT_RAW &&
            icm_gyro_z <= GYRO_CALIBRATION_RATE_LIMIT_RAW)
        {
            sum_x += icm_gyro_x;
            sum_y += icm_gyro_y;
            sum_z += icm_gyro_z;
            sum_x2 += (int32_t)icm_gyro_x * (int32_t)icm_gyro_x;
            sum_y2 += (int32_t)icm_gyro_y * (int32_t)icm_gyro_y;
            sum_z2 += (int32_t)icm_gyro_z * (int32_t)icm_gyro_z;
            accepted++;
        }

        delay_ms(10);
    }

    if (accepted >= GYRO_CALIBRATION_SAMPLES)
    {
        mean_x = (float)sum_x / (float)accepted;
        mean_y = (float)sum_y / (float)accepted;
        mean_z = (float)sum_z / (float)accepted;
        variance_x = (float)sum_x2 / (float)accepted - mean_x * mean_x;
        variance_y = (float)sum_y2 / (float)accepted - mean_y * mean_y;
        variance_z = (float)sum_z2 / (float)accepted - mean_z * mean_z;

        if (variance_x <= GYRO_CALIBRATION_MAX_VARIANCE_RAW2 &&
            variance_y <= GYRO_CALIBRATION_MAX_VARIANCE_RAW2 &&
            variance_z <= GYRO_CALIBRATION_MAX_VARIANCE_RAW2)
        {
            icm_gyro_bias_x = mean_x;
            icm_gyro_bias_y = mean_y;
            icm_gyro_bias_z = mean_z;
            icm_gyro_calibration_ok = 1U;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      ICM20602自检函数
//  @param      NULL
//  @return     void
//  @since      v1.0
//  使用示例：执行后可读取对应的全局变量
//-------------------------------------------------------------------------------------------------------------------
void icm20602_self4_check(void)
{
    uint8_t val;
    do
    {
        icm_simspi_r_reg_byte(ICM20602_WHO_AM_I, &val);
        // 卡在这里原因有以下几点
        // 1 MPU6050坏了，如果是新的这样的概率极低
        // 2 接线错误或者没有接好
        // 3 可能你需要外接上拉电阻，上拉到3.3V
    } while (0x2E != val);
}
/* icm20602 GPIO初始化 */
void icm20602_gpio_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(ICM20602_GPIO_CLK, ENABLE); // 使能GPIOA,GPIOE时钟

    GPIO_InitStructure.GPIO_Pin = ICM20602_SCK_Pin; // KEY0 KEY1 KEY2对应引脚
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;   // 普通输出模式
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;  // 推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Low_Speed; // 100M
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(ICM20602_SCK_GPIO_Port, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = ICM20602_MOSI_Pin;         // KEY0 KEY1 KEY2对应引脚
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;            // 普通输出模式
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;           // 推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Low_Speed;          // 100M
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;         //
    GPIO_Init(ICM20602_MOSI_GPIO_Port, &GPIO_InitStructure); // 初始化GPIOE2,3,4

    GPIO_InitStructure.GPIO_Pin = ICM20602_CS_Pin;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;          // 普通输出模式
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;         // 推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Low_Speed;        // 100M
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;       //
    GPIO_Init(ICM20602_CS_GPIO_Port, &GPIO_InitStructure); // 初始化GPIOE2,3,4

    GPIO_InitStructure.GPIO_Pin = ICM20602_MISO_Pin;         // KEY0 KEY1 KEY2对应引脚
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;             // 普通输入模式
    GPIO_InitStructure.GPIO_Speed = GPIO_Low_Speed;          // 100M
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;         // 下拉
    GPIO_Init(ICM20602_MISO_GPIO_Port, &GPIO_InitStructure); // 初始化GPIOE2,3,4
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      软件SPI，初始化ICM20602
//  @param      NULL
//  @return     void
//  @since      v1.0
//  使用示例：执行后可读取对应的全局变量
//-------------------------------------------------------------------------------------------------------------------
void icm20602_init_simspi(void)
{
    uint8_t val;

    //--------IO初始化------------------

    icm20602_gpio_init();

    //--------配置寄存器----------------
    icm20602_self4_check(); // 检测

    icm_simspi_w_reg_byte(ICM20602_PWR_MGMT_1, 0x80); // 复位设备
    delay_ms(2);
    do
    { // 等待复位成功
        icm_simspi_r_reg_byte(ICM20602_PWR_MGMT_1, &val);
    } while (0x41 != val);

    icm_simspi_w_reg_byte(ICM20602_PWR_MGMT_1, 0x01); // 时钟设置
    icm_simspi_w_reg_byte(ICM20602_PWR_MGMT_2, 0x00); // 开启陀螺仪和加速度计
    icm_simspi_w_reg_byte(ICM20602_CONFIG,
                          0x03); // 陀螺仪 41 Hz 低通，低于 100 Hz 采样的奈奎斯特频率
    icm_simspi_w_reg_byte(ICM20602_SMPLRT_DIV,
                          0x09); // 1 kHz/(1+9)=100 Hz，与姿态任务频率一致
    icm_simspi_w_reg_byte(ICM20602_GYRO_CONFIG, 0x00);    // ±250 dps
    icm_simspi_w_reg_byte(ICM20602_ACCEL_CONFIG, 0x10);   // ±8g
    icm_simspi_w_reg_byte(ICM20602_ACCEL_CONFIG_2, 0x03); // 加速度计 8 次平均，带宽 44.8 Hz
    // ICM20602_GYRO_CONFIG寄存器
    // 设置为:0x00 陀螺仪量程为:±250 dps     获取到的陀螺仪数据除以131
    // 可以转化为带物理单位的数据，单位为：°/s 设置为:0x08 陀螺仪量程为:±500 dps
    // 获取到的陀螺仪数据除以65.5          可以转化为带物理单位的数据，单位为：°/s 设置为:0x10
    // 陀螺仪量程为:±1000dps     获取到的陀螺仪数据除以32.8 可以转化为带物理单位的数据，单位为：°/s
    // 设置为:0x18 陀螺仪量程为:±2000dps     获取到的陀螺仪数据除以16.4
    // 可以转化为带物理单位的数据，单位为：°/s

    // ICM20602_ACCEL_CONFIG寄存器
    // 设置为:0x00 加速度计量程为:±2g          获取到的加速度计数据 除以16384
    // 可以转化为带物理单位的数据，单位：g(m/s^2) 设置为:0x08 加速度计量程为:±4g
    // 获取到的加速度计数据 除以8192       可以转化为带物理单位的数据，单位：g(m/s^2) 设置为:0x10
    // 加速度计量程为:±8g          获取到的加速度计数据 除以4096
    // 可以转化为带物理单位的数据，单位：g(m/s^2) 设置为:0x18 加速度计量程为:±16g
    // 获取到的加速度计数据 除以2048       可以转化为带物理单位的数据，单位：g(m/s^2)
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      获取ICM20602加速度计数据
//  @param      NULL
//  @return     void
//  @since      v1.0
//  使用示例：执行后可读取对应的全局变量
//-------------------------------------------------------------------------------------------------------------------
void get_icm20602_accdata_simspi(void)
{
    uint8_t dat[6];

    icm_simspi_r_reg_bytes(ICM20602_ACCEL_XOUT_H, dat, 6);
    icm_acc_x = (int16_t)(((uint16_t)dat[0] << 8 | dat[1]));
    icm_acc_y = (int16_t)(((uint16_t)dat[2] << 8 | dat[3]));
    icm_acc_z = (int16_t)(((uint16_t)dat[4] << 8 | dat[5]));
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      获取ICM20602陀螺仪数据
//  @param      NULL
//  @return     void
//  @since      v1.0
//  使用示例：执行后可读取对应的全局变量
//-------------------------------------------------------------------------------------------------------------------
void get_icm20602_gyro_simspi(void)
{
    uint8_t dat[6];

    icm_simspi_r_reg_bytes(ICM20602_GYRO_XOUT_H, dat, 6);
    icm_gyro_x = (int16_t)(((uint16_t)dat[0] << 8 | dat[1]));
    icm_gyro_y = (int16_t)(((uint16_t)dat[2] << 8 | dat[3]));
    icm_gyro_z = (int16_t)(((uint16_t)dat[4] << 8 | dat[5]));
}

/*
 * 一次连续读取加速度、温度和角速度共 14 字节。
 * 这样可保证三类数据来自同一内部采样时刻，并降低软件 SPI 调度抖动。
 */
void get_icm20602_motion6_simspi(void)
{
    uint8_t dat[14];

    icm_simspi_r_reg_bytes(ICM20602_ACCEL_XOUT_H, dat, 14);
    icm_acc_x = (int16_t)(((uint16_t)dat[0] << 8) | dat[1]);
    icm_acc_y = (int16_t)(((uint16_t)dat[2] << 8) | dat[3]);
    icm_acc_z = (int16_t)(((uint16_t)dat[4] << 8) | dat[5]);
    icm_temperature_raw = (int16_t)(((uint16_t)dat[6] << 8) | dat[7]);
    icm_gyro_x = (int16_t)(((uint16_t)dat[8] << 8) | dat[9]);
    icm_gyro_y = (int16_t)(((uint16_t)dat[10] << 8) | dat[11]);
    icm_gyro_z = (int16_t)(((uint16_t)dat[12] << 8) | dat[13]);

    /* 数据手册换算：326.8 LSB/℃，原始值为 0 时对应 25℃。 */
    icm_temperature_c = 25.0f + (float)icm_temperature_raw / 326.8f;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      通过SPI写一个byte,同时读取一个byte
//  @param      byte        发送的数据
//  @return     uint8_t       return 返回status状态
//  @since      v1.0
//  使用示例：执行后可读取对应的全局变量
//-------------------------------------------------------------------------------------------------------------------
uint8_t icm_simspi_wr_byte(uint8_t byte)
{
    uint8_t i;
    for (i = 0; i < 8; i++)
    {
        ICM20602_MOSI((BitAction)(byte & 0x80));
        byte <<= 1;
        ICM20602_SCK(0);
        byte |= ICM20602_MISO;
        ICM20602_SCK(1);
    }
    return (byte);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      将val写入cmd对应的寄存器地址,同时返回status字节
//  @param      cmd         命令字
//  @param      val         待写入寄存器的数值
//  @since      v1.0
//  使用示例：执行后可读取对应的全局变量
//-------------------------------------------------------------------------------------------------------------------
void icm_simspi_w_reg_byte(uint8_t cmd, uint8_t val)
{
    ICM20602_CSN(0);
    cmd |= ICM20602_SPI_W;
    icm_simspi_wr_byte(cmd);
    icm_simspi_wr_byte(val);
    ICM20602_CSN(1);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      读取cmd所对应的寄存器地址
//  @param      cmd         命令字
//  @param      *val        存储读取的数据地址
//  @since      v1.0
//  使用示例：执行后可读取对应的全局变量
//-------------------------------------------------------------------------------------------------------------------
void icm_simspi_r_reg_byte(uint8_t cmd, uint8_t *val)
{
    ICM20602_CSN(0);
    cmd |= ICM20602_SPI_R;
    icm_simspi_wr_byte(cmd);
    *val = icm_simspi_wr_byte(0);
    ICM20602_CSN(1);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      读取cmd所对应的寄存器地址
//  @param      cmd         命令字
//  @param      *val        存储读取的数据地址
//  @param      num         读取的数量
//  @since      v1.0
//  使用示例：执行后可读取对应的全局变量
//-------------------------------------------------------------------------------------------------------------------
void icm_simspi_r_reg_bytes(uint8_t cmd, uint8_t *val, uint8_t num)
{
    uint16_t i;
    ICM20602_CSN(0);
    cmd |= ICM20602_SPI_R;
    icm_simspi_wr_byte(cmd);
    for (i = 0; i < num; i++)
        val[i] = icm_simspi_wr_byte(0);
    ICM20602_CSN(1);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      将ICM20602数据转化为带有物理单位的数据
//  @param      NULL
//  @return     void
//  @since      v1.0
//  使用示例：执行后可读取对应的全局变量
//-------------------------------------------------------------------------------------------------------------------
float unit_icm_gyro_x;
float unit_icm_gyro_y;
float unit_icm_gyro_z;

float unit_icm_acc_x;
float unit_icm_acc_y;
float unit_icm_acc_z;
void icm20602_data_change(void)
{
    // ICM20602_GYRO_CONFIG寄存器
    // 设置为:0x00 陀螺仪量程为:±250 dps     获取到的陀螺仪数据除以131 可以转化为带物理单位的数据，
    // 单位为：°/s 设置为:0x08 陀螺仪量程为:±500 dps     获取到的陀螺仪数据除以65.5
    // 可以转化为带物理单位的数据，单位为：°/s 设置为:0x10 陀螺仪量程为:±1000dps
    // 获取到的陀螺仪数据除以32.8          可以转化为带物理单位的数据，单位为：°/s 设置为:0x18
    // 陀螺仪量程为:±2000dps     获取到的陀螺仪数据除以16.4 可以转化为带物理单位的数据，单位为：°/s

    // ICM20602_ACCEL_CONFIG寄存器
    // 设置为:0x00 加速度计量程为:±2g          获取到的加速度计数据 除以16384
    // 可以转化为带物理单位的数据，单位：g(m/s^2) 设置为:0x08 加速度计量程为:±4g
    // 获取到的加速度计数据 除以8192       可以转化为带物理单位的数据，单位：g(m/s^2) 设置为:0x10
    // 加速度计量程为:±8g          获取到的加速度计数据 除以4096
    // 可以转化为带物理单位的数据，单位：g(m/s^2) 设置为:0x18 加速度计量程为:±16g
    // 获取到的加速度计数据 除以2048       可以转化为带物理单位的数据，单位：g(m/s^2)
    unit_icm_gyro_x = (float)icm_gyro_x / 131.0f;
    unit_icm_gyro_y = (float)icm_gyro_y / 131.0f;
    unit_icm_gyro_z = (float)icm_gyro_z / 131.0f;

    unit_icm_acc_x = (float)icm_acc_x / 4096;
    unit_icm_acc_y = (float)icm_acc_y / 4096;
    unit_icm_acc_z = (float)icm_acc_z / 4096;
}
