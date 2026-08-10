/*
 * 文件：oled.c
 * 作用：驱动 128×64 OLED，并显示模式、电池、姿态和 IMU 状态。

 */

#include "oled.h"
#include "control.h"
#include "stdlib.h"
#include "oledfont.h"
extern volatile long Encoder_Left_Front, Encoder_Left_Back, Encoder_Right_Front, Encoder_Right_Back;

extern u32 calib_sample_count;

/* 1=主界面，0=PI调试界面。主循环每100 ms刷新。 */
u8 oledshow_flage = 1;

/*
 * OLED 使用 SSD1306 控制器和四线软件 SPI。
 * 显存按 128 列 × 8 页组织，每页对应垂直方向的 8 个像素。
 * 绘图函数只修改 OLED_GRAM，最后由 OLED_Refresh_Gram() 一次性刷新屏幕。
 */
u8 OLED_GRAM[128][8];

void OLED_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(macOLED_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin = macOLED_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;

    GPIO_Init(macOLED_GPIO_PORT, &GPIO_InitStructure);

    OLED_SDIN = 1;
    OLED_SCLK = 1;

    OLED_CS = 1;
    OLED_RS = 1;

    OLED_RST = 0;
    delay_ms(100);
    OLED_RST = 1;

    OLED_WR_Byte(0xAE, OLED_CMD); // 关闭显示，配置完成后再开启
    OLED_WR_Byte(0xD5, OLED_CMD); // 设置显示时钟分频
    OLED_WR_Byte(80, OLED_CMD);
    OLED_WR_Byte(0xA8, OLED_CMD); // 设置复用率为 1/64
    OLED_WR_Byte(0X3F, OLED_CMD);
    OLED_WR_Byte(0xD3, OLED_CMD); // 显示偏移为 0
    OLED_WR_Byte(0X00, OLED_CMD);
    OLED_WR_Byte(0x40, OLED_CMD); // 起始行 0
    OLED_WR_Byte(0x8D, OLED_CMD); // 开启内部电荷泵
    OLED_WR_Byte(0x14, OLED_CMD);
    OLED_WR_Byte(0x20, OLED_CMD); // 页寻址模式
    OLED_WR_Byte(0x02, OLED_CMD);
    OLED_WR_Byte(0xA1, OLED_CMD); // 段重映射
    OLED_WR_Byte(0xC0, OLED_CMD); // COM 扫描方向
    OLED_WR_Byte(0xDA, OLED_CMD); // COM 引脚配置
    OLED_WR_Byte(0x12, OLED_CMD);
    OLED_WR_Byte(0x81, OLED_CMD); // 对比度
    OLED_WR_Byte(0xEF, OLED_CMD);
    OLED_WR_Byte(0xD9, OLED_CMD); // 预充电周期
    OLED_WR_Byte(0xf1, OLED_CMD);
    OLED_WR_Byte(0xDB, OLED_CMD); // VCOMH 电平
    OLED_WR_Byte(0x30, OLED_CMD);
    OLED_WR_Byte(0xA4, OLED_CMD); // 使用显存内容显示
    OLED_WR_Byte(0xA6, OLED_CMD); // 正常显示，不反色
    OLED_WR_Byte(0xAF, OLED_CMD); // 开启显示
    OLED_Clear();
}

// 清空内存显存；调用者决定何时刷新到 OLED
void OLED_Clear(void)
{
    u8 i, n;
    for (i = 0; i < 8; i++)
        for (n = 0; n < 128; n++)
            OLED_GRAM[n][i] = 0X00;
}

// 将 128×64 内存显存按页发送到 SSD1306
void OLED_Refresh_Gram(void)
{
    u8 i, n;
    for (i = 0; i < 8; i++)
    {
        OLED_WR_Byte(0xb0 + i, OLED_CMD); // 选择第 0～7 页
        OLED_WR_Byte(0x00, OLED_CMD);     // 列地址低 4 位
        OLED_WR_Byte(0x10, OLED_CMD);     // 列地址高 4 位
        for (n = 0; n < 128; n++)
            OLED_WR_Byte(OLED_GRAM[n][i], OLED_DATA);
    }
}

/* 在 (x,y) 显示一个 ASCII 字符；size 可选 12/16/24，mode=1 为点亮像素。 */
void OLED_ShowChar(u8 x, u8 y, u8 chr, u8 size, u8 mode)
{
    u8 temp, t, t1;
    u8 y0 = y;
    u8 csize = (size / 8 + ((size % 8) ? 1 : 0)) * (size / 2); // 一个字符占用的字模字节数
    chr = chr - ' ';                                           // 字库从空格开始编号
    for (t = 0; t < csize; t++)
    {
        if (size == 12)
            temp = asc2_1206[chr][t];
        else if (size == 16)
            temp = asc2_1608[chr][t];
        else if (size == 24)
            temp = asc2_2412[chr][t];
        else
            return; // 不支持的字号
        for (t1 = 0; t1 < 8; t1++)
        {
            if (temp & 0x80)
                OLED_DrawPoint(x, y, mode);
            else
                OLED_DrawPoint(x, y, !mode);
            temp <<= 1;
            y++;
            if ((y - y0) == size)
            {
                y = y0;
                x++;
                break;
            }
        }
    }
}

// 计算无符号整数 m 的 n 次方
u32 mypow(u8 m, u8 n)
{
    u32 result = 1;
    while (n--)
        result *= m;
    return result;
}

/* 显示带符号整数；len 为总显示位数，前导零用空格代替。 */
void OLED_ShowNum(u8 x, u8 y, int32_t num, u8 len, u8 size)
{
    u8 sign = 0, last_temp = 0, now_temp = 0;
    u8 t, temp;
    u8 enshow = 0;
    u8 flag = 0;

    if (num < 0)
    {
        num = -num;
        sign = 1;
    }

    for (t = 0; t < len; t++) // num 235    len 5
    {
        temp = (num / mypow(10, len - t - 1)) % 10;
        last_temp = now_temp;
        now_temp = temp;

        if (enshow == 0 && t < (len - 1))
        {
            if (temp == 0)
            {
                OLED_ShowChar(x + (size / 2) * t, y, ' ', size, 1);
                continue;
            }
            else
                enshow = 1;
        }

        if (sign == 0)
        {
            OLED_ShowChar(x + (size / 2) * t, y, temp + '0', size, 1);
        }
        else
        {
            if (now_temp != 0 && last_temp == 0 && flag == 0)
            {
                OLED_ShowChar(x + (size / 2) * (t - 1), y, '-', size, 1);
                flag = 1;
            }
            OLED_ShowChar(x + (size / 2) * t, y, temp + '0', size, 1);
        }
    }
}

/* 显示以 '\0' 结尾的可打印 ASCII 字符串，超出屏幕时自动换行。 */
void OLED_ShowString(u8 x, u8 y, const u8 *p, u8 size)
{
    while ((*p <= '~') && (*p >= ' '))
    {
        if (x > (128 - (size / 2)))
        {
            x = 0;
            y += size;
        }
        if (y > (64 - size))
        {
            y = x = 0;
            OLED_Clear();
        }
        OLED_ShowChar(x, y, *p, size, 1);
        x += size / 2;
        p++;
    }
}

/* 通过软件 SPI 向 SSD1306 写 1 字节；cmd=OLED_CMD/OLED_DATA。 */
void OLED_WR_Byte(u8 dat, u8 cmd)
{
    u8 i;
    OLED_RS = cmd; // 选择命令或数据模式
    OLED_CS = 0;
    for (i = 0; i < 8; i++)
    {
        OLED_SCLK = 0;
        if (dat & 0x80)
            OLED_SDIN = 1;
        else
            OLED_SDIN = 0;
        OLED_SCLK = 1;
        dat <<= 1;
    }
    OLED_CS = 1;
    OLED_RS = 1;
}

// 开启 OLED 显示和内部升压
void OLED_Display_On(void)
{
    OLED_WR_Byte(0X8D, OLED_CMD); // 设置电荷泵
    OLED_WR_Byte(0X14, OLED_CMD); // DCDC ON
    OLED_WR_Byte(0XAF, OLED_CMD); // DISPLAY ON
}
// 关闭 OLED 显示和内部升压
void OLED_Display_Off(void)
{
    OLED_WR_Byte(0X8D, OLED_CMD); // 设置电荷泵
    OLED_WR_Byte(0X10, OLED_CMD); // DCDC OFF
    OLED_WR_Byte(0XAE, OLED_CMD); // DISPLAY OFF
}

/* 修改显存中的单个像素：t=1 点亮，t=0 熄灭。 */
void OLED_DrawPoint(u8 x, u8 y, u8 t)
{
    u8 pos, bx, temp = 0;
    if (x > 127 || y > 63)
        return; // 忽略越界坐标
    pos = 7 - y / 8;
    bx = y % 8;
    temp = 1 << (7 - bx);
    if (t)
        OLED_GRAM[x][pos] |= temp;
    else
        OLED_GRAM[x][pos] &= ~temp;
}
/* 填充矩形区域；dot=1 点亮，dot=0 清除，并立即刷新屏幕。 */
void OLED_Fill(u8 x1, u8 y1, u8 x2, u8 y2, u8 dot)
{
    u8 x, y;
    for (x = x1; x <= x2; x++)
    {
        for (y = y1; y <= y2; y++)
            OLED_DrawPoint(x, y, dot);
    }
    OLED_Refresh_Gram();
}

// 显示固定宽度整数，空白高位补零
void OLED_ShowNum_Left(u8 x, u8 y, int32_t num, u8 len, u8 size)
{
    int i, j;

    for (i = 1; i < len; i++)
    {
        if (num < mypow(10, i))
        {
            break;
        }
    }
    j = len - i;

    OLED_ShowNum(x, y, num, len, size);
    for (i = 0; i < j; i++)
    {
        OLED_ShowChar(x + (size / 2) * (i), y, '0', size, 1);
    }
}

/* 显示浮点数；int_len/dec_len 分别表示整数和小数位数。 */
void OLED_ShowFloat(u8 x, u8 y, float num, u8 int_len, u8 dec_len, u8 size)
{
    int integer;
    int decimal;
    u8 csize = size / 2;

    integer = (int)num;
    decimal = abs((num - (float)integer) * mypow(10.0, dec_len));

    OLED_ShowNum(x, y, integer, int_len + 1, size); // 额外预留一位符号位置
    if (num < 0 && integer == 0)
    {
        OLED_ShowChar(x + int_len * 6 - 6, y, '-', size, 1);
    }
    OLED_DrawPoint(x + (int_len + 1) * csize + 1, y + size - 3, 1);
    OLED_ShowNum_Left(x + (int_len + 1) * csize + 3, y, decimal, dec_len, size);
}

/*
 * 编码器累计值校准页：显示四轮累计计数的绝对值、平均值和采样次数。
 * 当前主界面不调用此页，需要标定时可临时在 oled_show() 中切换。
 */
void oled_show_encoder_acc(void)
{
    s32 a = Encoder_Left_Front > 0 ? Encoder_Left_Front : -Encoder_Left_Front;
    s32 b = Encoder_Right_Front > 0 ? Encoder_Right_Front : -Encoder_Right_Front;
    s32 c = Encoder_Left_Back > 0 ? Encoder_Left_Back : -Encoder_Left_Back;
    s32 d = Encoder_Right_Back > 0 ? Encoder_Right_Back : -Encoder_Right_Back;
    s32 avg = (a + b + c + d) / 4;

    OLED_ShowString(0, 0, "CALIB ACC:", 12);
    OLED_ShowString(72, 0, "ON ", 12);

    OLED_ShowString(0, 15, "A:", 12);
    OLED_ShowNum(15, 15, a, 5, 12);
    OLED_ShowString(72, 15, "B:", 12);
    OLED_ShowNum(87, 15, b, 5, 12);

    OLED_ShowString(0, 30, "C:", 12);
    OLED_ShowNum(15, 30, c, 5, 12);
    OLED_ShowString(72, 30, "D:", 12);
    OLED_ShowNum(87, 30, d, 5, 12);

    OLED_ShowString(0, 45, "Avg:", 12);
    OLED_ShowNum(27, 45, avg, 5, 12);
    OLED_ShowString(72, 45, "N:", 12);
    OLED_ShowNum(87, 45, calib_sample_count, 5, 12);
}

static void oled_show_normal(void)
{
    u16 battery_mv = Battery_GetVoltageMv();

    OLED_Clear();

    // 第 1 行：控制模式与电池电压
    OLED_ShowString(0, 0, "M:", 12);
    if (mode_choose == 1)
        OLED_ShowString(12, 0, "ROS", 12);
    else
        OLED_ShowString(12, 0, "BT", 12);
    OLED_ShowString(87, 0, "B:", 12);
    OLED_ShowNum(99, 0, battery_mv / 1000U, 2, 12);
    OLED_DrawPoint(113, 10, 1);
    OLED_ShowNum(115, 0, (battery_mv % 1000U) / 100U, 1, 12);
    OLED_ShowChar(121, 0, 'V', 12, 1);

    // 第 2 行：底盘结构与蓝牙速度档位对应的线速度
    OLED_ShowString(0, 10, "Move:", 12);
    if (Movement_choose == 1)
        OLED_ShowString(40, 10, "Mec", 12);
    else
        OLED_ShowString(40, 10, "Akm", 12);
    OLED_ShowNum(65, 10, 120 + 40 * Bluetooth_Speed_Level, 3, 12);

    // 第 3～5 行：姿态角，单位为度
    OLED_ShowString(0, 20, "Pitch:", 12);
    OLED_ShowFloat(35, 20, Pitch, 2, 1, 12);
    OLED_ShowString(65, 20, "deg", 12);

    OLED_ShowString(0, 30, "YAW:", 12);
    OLED_ShowFloat(35, 30, Yaw, 2, 1, 12);
    OLED_ShowString(65, 30, "deg", 12);
    // S=静止且 ZARU 生效，M=运动积分，!=启动校准失败
    OLED_ShowChar(100, 30,
                  !icm_gyro_calibration_ok ? '!' : (IMU_BiasKalman_IsStationary() ? 'S' : 'M'), 12,
                  1);

    OLED_ShowString(0, 40, "Roll:", 12);
    OLED_ShowFloat(35, 40, Roll, 2, 1, 12);
    OLED_ShowString(65, 40, "deg", 12);

    // 第 6 行：主循环累计运行时间
    OLED_ShowString(0, 50, "Main:", 12);
    OLED_ShowNum(35, 50, time_show_main / 10, 4, 12);
    OLED_ShowString(60, 50, "s", 12);

    OLED_Refresh_Gram();
}

/* 显示固定宽度的带符号数，例如 digits=3、value=-23 显示为 -023。 */
static void oled_show_signed_num(u8 x, u8 y, int32_t value, u8 digits)
{
    int32_t magnitude;

    if (value < 0)
    {
        OLED_ShowChar(x, y, '-', 12, 1);
        magnitude = -value;
    }
    else
    {
        OLED_ShowChar(x, y, '+', 12, 1);
        magnitude = value;
    }

    OLED_ShowNum_Left(x + 6, y, magnitude, digits, 12);
}

/*
 * 显示单轮 PI 数据，格式为“A T-023 E-022 P+1200”。
 * T、E 均放大 10 倍显示，因此 -023 表示 -2.3 count/5ms。
 */
static void oled_show_pi_wheel(u8 y, u8 wheel_name, float target, int32_t encoder_x10, int32_t pwm)
{
    int32_t target_x10;

    if (target >= 0.0f)
        target_x10 = (int32_t)(target * 10.0f + 0.5f);
    else
        target_x10 = (int32_t)(target * 10.0f - 0.5f);

    OLED_ShowChar(0, y, wheel_name, 12, 1);

    OLED_ShowString(6, y, " T", 12);
    oled_show_signed_num(18, y, target_x10, 3);

    OLED_ShowString(42, y, " E", 12);
    oled_show_signed_num(54, y, encoder_x10, 3);

    OLED_ShowString(78, y, " P", 12);
    oled_show_signed_num(90, y, pwm, 4);
}

/* PI 调试页：每 100 ms 刷新目标值、编码器反馈和 PWM。 */
static void oled_show_pi_tuning(void)
{
    static int32_t encoder_sum_a = 0;
    static int32_t encoder_sum_b = 0;
    static int32_t encoder_sum_c = 0;
    static int32_t encoder_sum_d = 0;
    static u8 sample_count = 0;

    int32_t encoder_a_x10;
    int32_t encoder_b_x10;
    int32_t encoder_c_x10;
    int32_t encoder_d_x10;

    encoder_sum_a += MOTOR_A.Encoder;
    encoder_sum_b += MOTOR_B.Encoder;
    encoder_sum_c += MOTOR_C.Encoder;
    encoder_sum_d += MOTOR_D.Encoder;
    sample_count++;

    if (sample_count < 1)
        return;

    encoder_a_x10 = encoder_sum_a * 10 / sample_count;
    encoder_b_x10 = encoder_sum_b * 10 / sample_count;
    encoder_c_x10 = encoder_sum_c * 10 / sample_count;
    encoder_d_x10 = encoder_sum_d * 10 / sample_count;

    encoder_sum_a = 0;
    encoder_sum_b = 0;
    encoder_sum_c = 0;
    encoder_sum_d = 0;
    sample_count = 0;

    OLED_Clear();

    OLED_ShowString(0, 0, "KP", 12);
    OLED_ShowNum_Left(12, 0, (int32_t)Velocity_KP, 3, 12);
    OLED_ShowString(30, 0, " KI", 12);
    OLED_ShowNum_Left(48, 0, (int32_t)Velocity_KI, 3, 12);
    OLED_ShowString(66, 0, " T/E*10", 12);

    // A/B 轮反馈方向与目标定义相反，显示时统一为机器人前进方向为正。
    oled_show_pi_wheel(13, 'A', -MOTOR_A.Target, encoder_a_x10, (int32_t)MOTOR_A.Motor_Pwm);

    oled_show_pi_wheel(26, 'B', -MOTOR_B.Target, encoder_b_x10, (int32_t)MOTOR_B.Motor_Pwm);

    oled_show_pi_wheel(39, 'C', MOTOR_C.Target, encoder_c_x10, (int32_t)MOTOR_C.Motor_Pwm);

    oled_show_pi_wheel(52, 'D', MOTOR_D.Target, encoder_d_x10, (int32_t)MOTOR_D.Motor_Pwm);

    OLED_Refresh_Gram();
}

void oled_show(void)
{
    if (oledshow_flage == 1)
        oled_show_normal();
    else
        oled_show_pi_tuning();
}

unsigned char i;          // DataScope 发送循环索引
unsigned char Send_Count; // 当前 DataScope 帧长度

void DataScope_send(void)
{

    DataScope_Get_Channel_Data(12, 1);
    DataScope_Get_Channel_Data(24, 2);
    DataScope_Get_Channel_Data(0, 3);
    DataScope_Get_Channel_Data(0, 5);
    DataScope_Get_Channel_Data(0, 6);
    DataScope_Get_Channel_Data(0, 7);
    DataScope_Get_Channel_Data(0, 8);
    DataScope_Get_Channel_Data(0, 9);
    DataScope_Get_Channel_Data(0, 10);
    Send_Count = DataScope_Data_Generate(10);
    for (i = 0; i < Send_Count; i++)
    {
        while ((USART1->SR & 0X40) == 0)
            ;
        USART1->DR = DataScope_OutPut_Buffer[i];
    }
}
