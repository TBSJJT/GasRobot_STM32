/* 文件：ws2812.c；作用：产生 WS2812 单总线时序并实现灯效控制。 */

#include "WS2812.h"
#include "delay.h"

// Some Static Colors
RGBColor_TypeDef RED = {255, 0, 0};
RGBColor_TypeDef GREEN = {0, 255, 0};
RGBColor_TypeDef YELLOW = {255, 255, 0};
RGBColor_TypeDef BLUE = {0, 0, 255};
RGBColor_TypeDef PURPLE = {65, 105, 225};
RGBColor_TypeDef ORANGE = {255, 120, 0};
RGBColor_TypeDef PINK = {255, 20, 147};
RGBColor_TypeDef SKY = {0, 191, 255};
RGBColor_TypeDef BLACK = {0, 0, 0};
RGBColor_TypeDef WHITE = {255, 255, 255};

RGBColor_TypeDef RED_CHANGE = {255, 0, 0};
RGBColor_TypeDef GREEN_CHANGE = {0, 255, 0};
RGBColor_TypeDef YELLOW_CHANGE = {255, 255, 0};
RGBColor_TypeDef BLUE_CHANGE = {0, 0, 255};
RGBColor_TypeDef PURPLE_CHANGE = {65, 105, 225};
RGBColor_TypeDef ORANGE_CHANGE = {255, 120, 0};
RGBColor_TypeDef PINK_CHANGE = {255, 20, 147};
RGBColor_TypeDef SKY_CHANGE = {0, 191, 255};

u8 pixelBuffer[Pixel_S1_NUM][24]; // 灯珠

/***********************************************************************************************
**     name: WS2812b_Configuration
** function:  WS2812B SPI DMA总线初始化
**parameter: void
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void WS2812b_Configuration(void)
{

    GPIO_InitTypeDef GPIO_InitStructure;
    SPI_InitTypeDef SPI_InitStructure;
    DMA_InitTypeDef DMA_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE); // 使能GPIOB时钟
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);  // 使能SPI2时钟
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);  // DMA1时钟使能

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;         // PB15复用功能输出
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;       // 复用功能
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;     // 推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz; // 100MHz
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;       // 上拉
    GPIO_Init(GPIOB, &GPIO_InitStructure);             // 初始化

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource15, GPIO_AF_SPI2); // PB15复用为 SPI2_MOSI

    SPI_InitStructure.SPI_Direction =
        SPI_Direction_2Lines_FullDuplex; // 设置SPI单向或者双向的数据模式:SPI设置为双线双向全双工
    SPI_InitStructure.SPI_Mode = SPI_Mode_Master; // 设置SPI工作模式:设置为主SPI
    SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b; // 设置SPI的数据大小:SPI发送接收8位帧结构
    SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low; // 串行同步时钟的空闲状态为高电平
    SPI_InitStructure.SPI_CPHA =
        SPI_CPHA_2Edge; // 串行同步时钟的第二个跳变沿（上升或下降）数据被采样
    SPI_InitStructure.SPI_NSS =
        SPI_NSS_Soft; // NSS信号由硬件（NSS管脚）还是软件（使用SSI位）管理:内部NSS信号有SSI位控制
    SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8; // 42M/8=5.25M
    SPI_InitStructure.SPI_FirstBit =
        SPI_FirstBit_MSB; // 指定数据传输从MSB位还是LSB位开始:数据传输从MSB位开始
    SPI_InitStructure.SPI_CRCPolynomial = 7; // CRC值计算的多项式
    SPI_Init(SPI2, &SPI_InitStructure); // 根据SPI_InitStruct中指定的参数初始化外设SPIx寄存器

    SPI_NSSInternalSoftwareConfig(SPI2, SPI_NSSInternalSoft_Set); // 软件NSS保持高电平
    SPI_Cmd(SPI2, ENABLE); // 使能SPI外设

    DMA_DeInit(DMA1_Stream4);

    while (DMA_GetCmdStatus(DMA1_Stream4) != DISABLE)
    {
    } // 等待DMA可配置

    DMA_InitStructure.DMA_Channel = DMA_Channel_0;                   // 通道选择
    DMA_InitStructure.DMA_PeripheralBaseAddr = (u32)&SPI2->DR;       // DMA外设地址
    DMA_InitStructure.DMA_Memory0BaseAddr = (u32)pixelBuffer;        // DMA 存储器0地址
    DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;          // 存储器到外设模式
    DMA_InitStructure.DMA_BufferSize = Pixel_S1_NUM * 24;            // 数据传输量
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable; // 外设非增量模式
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;          // 存储器增量模式
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte; // 外设数据长度:8位
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte; // 存储器数据长度:8位
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;                   // 使用普通模式
    DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;           // 中等优先级
    DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
    DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_Full;
    DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single; // 存储器突发单次传输
    DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single; // 外设突发单次传输
    DMA_Init(DMA1_Stream4, &DMA_InitStructure);                         // 初始化DMA Stream

    SPI_I2S_DMACmd(SPI2, SPI_I2S_DMAReq_Tx, ENABLE); // 使能SPI2的DMA发送
    DMA_Cmd(DMA1_Stream4, DISABLE);                  // 关闭DMA传输
    while (DMA_GetCmdStatus(DMA1_Stream4) != DISABLE)
    {
    }                                                        // 确保DMA可以被设置
    DMA_SetCurrDataCounter(DMA1_Stream4, Pixel_S1_NUM * 24); // 数据传输量
    DMA_Cmd(DMA1_Stream4, ENABLE);

    delay_ms(1);
    RGB_BLACK(Pixel_S1_NUM); // RGB RESET
    delay_ms(1);
}

/***********************************************************************************************
**     name: rgb_SetColor
** function: 设定某个RGB LED的颜色
**parameter: void
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void rgb_SetColor(u8 LedId, RGBColor_TypeDef Color)
{

    u8 i;

    if (LedId > (Pixel_S1_NUM))
    {
        return; // 防止灯珠索引越界
    }

    for (i = 0; i <= 7; i++)
    {
        pixelBuffer[LedId][i] = ((Color.G & (1 << (7 - i))) ? (CODE1) : CODE0);
    }
    for (i = 8; i <= 15; i++)
    {
        pixelBuffer[LedId][i] = ((Color.R & (1 << (15 - i))) ? (CODE1) : CODE0);
    }
    for (i = 16; i <= 23; i++)
    {
        pixelBuffer[LedId][i] = ((Color.B & (1 << (23 - i))) ? (CODE1) : CODE0);
    }
}

/***********************************************************************************************
**     name: rgb_SendArray
** function: Configure colors to RGB pixel series.
             RGBColor_TypeDef: pointer to a RGBColor_TypeDef structure that contains the color
configuration information for the RGB pixel.
**parameter: void
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void rgb_SendArray(void)
{

    if (DMA_GetFlagStatus(DMA1_Stream4, DMA_FLAG_TCIF4) != RESET)
    { // 等待DMA1_Stream4传输完成
        DMA_ClearFlag(
            DMA1_Stream4,
            DMA_FLAG_TCIF4); // 清除DMA1_Stream4传输完成标志
        SPI_I2S_DMACmd(SPI2, SPI_I2S_DMAReq_Tx, ENABLE); // 使能SPI2的DMA发送
        DMA_Cmd(DMA1_Stream4, DISABLE);                  // 关闭DMA传输
        while (DMA_GetCmdStatus(DMA1_Stream4) != DISABLE)
        {
        }                                                        // 确保DMA可以被设置
        DMA_SetCurrDataCounter(DMA1_Stream4, Pixel_S1_NUM * 24); // 数据传输量
        DMA_Cmd(DMA1_Stream4, ENABLE);                           // 开启DMA传输
    }
}

/***********************************************************************************************
**     name: RGB_Marquee
** function: Marquee
**parameter: Pixel_LEN 灯珠数  RGBColor_TypeDef color  frequency
**   return: void
**     date: 2021/9/3
**   create: AHZ
frequency:1-100Hz(10ms-1000ms)
************************************************************************************************/
void RGB_Marquee(u16 Pixel_LEN, u8 frequency, u8 mode)
{

    u8 i;
    RGBColor_TypeDef color;
    int time_dis = 100 / frequency;
    static int time_count, timing;
    time_count++;
    if (time_count % time_dis == 0)
        timing += 1;

    if (mode == 0)
    {
        color = RED; // RED Marquee light
    }
    else if (mode == 1)
    {
        color = GREEN; // GREEN Marquee light
    }
    else if (mode == 2)
    {
        color = YELLOW; // YELLOW Marquee light
    }
    else if (mode == 3)
    {
        color = BLUE; // BLUE Marquee light
    }
    else if (mode == 4)
    {
        color = PURPLE; // PURPLE Marquee light
    }
    else if (mode == 5)
    {
        color = ORANGE; // ORANGE Marquee light
    }
    else if (mode == 6)
    {
        color = PINK; // PINK Marquee light
    }
    else if (mode == 7)
    {
        color = SKY; // SKY Marquee light
    }

    for (i = 0; i < Pixel_LEN; i++)
    {
        if (timing % Pixel_LEN == i)
            rgb_SetColor(i, color);
        else
            rgb_SetColor(i, BLACK);
    }
    rgb_SendArray();
}

/***********************************************************************************************
**     name: RGB_Breathing
** function: RGB_Breathing
**parameter: Pixel_LEN 灯珠数  u8 mode
**   return: void
**     date: 2021/9/3
**   create: AHZ
************************************************************************************************/
void RGB_Breathing(u16 Pixel_LEN, u8 mode)
{

    u8 i, color;
    static u8 time;
    time += 1;

    if (mode == 0)
    {
        color = RED_BREATH; // RED Breathing light
    }
    else if (mode == 1)
    {
        color = GREEN_BREATH; // GREEN Breathing light
    }
    else if (mode == 2)
    {
        color = YELLOW_BREATH; // YELLOW Breathing light
    }
    else if (mode == 3)
    {
        color = BLUE_BREATH; // BLUE Breathing light
    }
    else if (mode == 4)
    {
        color = PURPLE_BREATH; // PURPLE Breathing light
    }
    else if (mode == 5)
    {
        color = ORANGE_BREATH; // ORANGE Breathing light
    }
    else if (mode == 6)
    {
        color = PINK_BREATH; // PINK Breathing light
    }
    else if (mode == 7)
    {
        color = SKY_BREATH; // SKY Breathing light
    }

    for (i = 0; i < Pixel_LEN; i++)
    {
        if (color == RED_BREATH && time % 10 == 0)
        {
            RED_CHANGE.B += 1;
            rgb_SetColor(i, RED_CHANGE);
        }
        else if (color == GREEN_BREATH && time % 10 == 0)
        {
            GREEN_CHANGE.B += 1;
            rgb_SetColor(i, GREEN_CHANGE);
        }
        else if (color == YELLOW_BREATH && time % 10 == 0)
        {
            YELLOW_CHANGE.G -= 1;
            rgb_SetColor(i, YELLOW_CHANGE);
        }
        else if (color == BLUE_BREATH && time % 10 == 0)
        {
            BLUE_CHANGE.R += 1;
            BLUE_CHANGE.G += 1;
            rgb_SetColor(i, BLUE_CHANGE);
        }
        else if (color == PURPLE_BREATH && time % 10 == 0)
        {
            PURPLE_CHANGE.G += 1;
            rgb_SetColor(i, PURPLE_CHANGE);
        }
        else if (color == ORANGE_BREATH && time % 10 == 0)
        {
            ORANGE_CHANGE.R -= 1;
            rgb_SetColor(i, ORANGE_CHANGE);
        }
        else if (color == PINK_BREATH && time % 10 == 0)
        {
            PINK_CHANGE.R -= 1;
            rgb_SetColor(i, PINK_CHANGE);
        }
        else if (color == SKY_BREATH && time % 10 == 0)
        {
            SKY_CHANGE.G -= 1;
            if (SKY_CHANGE.G == 0)
                SKY_CHANGE.G = 191;
            rgb_SetColor(i, SKY_CHANGE);
        }
    }
    rgb_SendArray();
}

/***********************************************************************************************
**     name: RGB_RED
** function: 设定颜色为RED
**parameter: Pixel_LEN 灯珠数
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void RGB_RED(u16 Pixel_LEN)
{

    u8 i;

    for (i = 0; i < Pixel_LEN; i++)
    {
        rgb_SetColor(i, RED);
    }

    rgb_SendArray();
}

/***********************************************************************************************
**     name: RGB_PURPLE
** function: 设定颜色为PURPLE
**parameter: Pixel_LEN 灯珠数
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void RGB_PURPLE(u16 Pixel_LEN)
{

    u8 i;

    for (i = 0; i < Pixel_LEN; i++)
    {
        rgb_SetColor(i, PURPLE);
    }

    rgb_SendArray();
}
/***********************************************************************************************
**     name: RGB_SKY
** function: 设定颜色为SKY
**parameter: Pixel_LEN 灯珠数
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void RGB_SKY(u16 Pixel_LEN)
{

    u8 i;

    for (i = 0; i < Pixel_LEN; i++)
    {
        rgb_SetColor(i, SKY);
    }

    rgb_SendArray();
}

/***********************************************************************************************
**     name: RGB_ORANGE
** function: 设定颜色为ORANGE
**parameter: Pixel_LEN 灯珠数
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void RGB_ORANGE(u16 Pixel_LEN)
{

    u8 i;

    for (i = 0; i < Pixel_LEN; i++)
    {
        rgb_SetColor(i, ORANGE);
    }

    rgb_SendArray();
}

/***********************************************************************************************
**     name: RGB_GREEN
** function: 设定颜色为GREEN
**parameter: Pixel_LEN 灯珠数
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void RGB_GREEN(u16 Pixel_LEN)
{

    u8 i;

    for (i = 0; i < Pixel_LEN; i++)
    {
        rgb_SetColor(i, GREEN);
    }

    rgb_SendArray();
}

/***********************************************************************************************
**     name: RGB_BLUE
** function: 设定颜色为BLUE
**parameter: Pixel_LEN 灯珠数
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void RGB_BLUE(u16 Pixel_LEN)
{

    u8 i;

    for (i = 0; i < Pixel_LEN; i++)
    {
        rgb_SetColor(i, BLUE);
    }

    rgb_SendArray();
}

/***********************************************************************************************
**     name: RGB_YELLOW
** function: 设定颜色为YELLOW
**parameter: Pixel_LEN 灯珠数
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void RGB_YELLOW(u16 Pixel_LEN)
{

    u8 i;

    for (i = 0; i < Pixel_LEN; i++)
    {
        rgb_SetColor(i, YELLOW);
    }

    rgb_SendArray();
}

/***********************************************************************************************
**     name: RGB_BLACK
** function: 设定颜色为all-off
**parameter: Pixel_LEN 灯珠数
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void RGB_BLACK(u16 Pixel_LEN)
{

    u8 i;

    for (i = 0; i < Pixel_LEN; i++)
    {
        rgb_SetColor(i, BLACK);
    }

    rgb_SendArray();
}

/***********************************************************************************************
**     name: RGB_WHITE
** function: 设定颜色为WHITE
**parameter: Pixel_LEN 灯珠数
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void RGB_WHITE(u16 Pixel_LEN)
{

    u8 i;

    for (i = 0; i < Pixel_LEN; i++)
    {
        rgb_SetColor(i, WHITE);
    }

    rgb_SendArray();
}

/***********************************************************************************************
**     name: Colourful_Wheel
** function: 将颜色转换为GRB
**parameter: WheelPos 颜色数值
**   return: RGBColor_TypeDef 颜色GRB
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
RGBColor_TypeDef Colourful_Wheel(u8 WheelPos)
{

    RGBColor_TypeDef color;
    WheelPos = 255 - WheelPos;

    if (WheelPos < 85)
    {
        color.R = 255 - WheelPos * 3;
        color.G = 0;
        color.B = WheelPos * 3;
        return color;
    }
    if (WheelPos < 170)
    {
        WheelPos -= 85;
        color.R = 0;
        color.G = WheelPos * 3;
        color.B = 255 - WheelPos * 3;
        return color;
    }

    WheelPos -= 170;
    color.R = WheelPos * 3;
    color.G = 255 - WheelPos * 3;
    color.B = 0;

    return color;
}

/***********************************************************************************************
**     name: rainbowCycle
** function: 呼吸灯功能
**parameter: Pixel_LEN 灯珠数
**   return: void
**     date: 2019/12/27
**   create: @曼珠沙华
************************************************************************************************/
void rainbowCycle(u8 Pixel_LEN)
{

    u16 i, j = 0;

    for (j = 0; j < 1023; j++)
    { // 1 cycles of all colors on wheel
        for (i = 0; i < Pixel_LEN; i++)
        {
            rgb_SetColor(i, Colourful_Wheel(((i * 256 / Pixel_LEN) + j) & 255));
        }
        rgb_SendArray();
        delay_ms(200);
    }
}

/************************************* (C) COPYRIGHT 2019 @曼珠沙华
 * **********************************************/
/*********************************************   END OF FILE
 * ***************************************************/
