/* 文件：uart4_NRF.c；作用：通过 UART4 与 NRF/上位机交换调试数据。 */

#include "uart4_NRF.h"

#if EN_UART4_RX                 // 如果使能了接收
u8 UART_RX_BUF4[UART_REC_LEN4]; // 接收缓冲,最大UART_REC_LEN个字节.
u16 UART_RX_STA4 = 1;           // 接收状态标记

// RX-PC10 TX-PC11

void uart4_NRF_init(u32 bound) // 串口4初始化函数
{
    // GPIO端口设置
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE); // 使能GPIOC时钟
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE); // 使能UART4时钟

    // 串口4对应引脚复用映射
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4); // GPIOC10复用为UART4
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4); // GPIOC11复用为UART4

    // UART4端口配置
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11; // GPIOC10与GPIOC11
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;             // 复用功能
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;        // 速度50MHz
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;           // 推挽复用输出
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;             // 上拉
    GPIO_Init(GPIOC, &GPIO_InitStructure);                   // 初始化PC10，PC11

    // UART4 初始化设置
    USART_InitStructure.USART_BaudRate = bound;                 // 波特率设置
    USART_InitStructure.USART_WordLength = USART_WordLength_8b; // 字长为8位数据格式
    USART_InitStructure.USART_StopBits = USART_StopBits_1;      // 一个停止位
    USART_InitStructure.USART_Parity = USART_Parity_No;         // 无奇偶校验位
    USART_InitStructure.USART_HardwareFlowControl =
        USART_HardwareFlowControl_None;                             // 无硬件数据流控制
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx; // 收发模式
    USART_Init(UART4, &USART_InitStructure);                        // 初始化串口3

    USART_Cmd(UART4, ENABLE); // 使能串口4

#if EN_UART4_RX
    USART_ITConfig(UART4, USART_IT_RXNE, ENABLE); // 开启相关中断

    // Usart1 NVIC 配置
    NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;          // 串口4中断通道
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1; // 抢占优先级1
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;        // 子优先级1
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;           // IRQ通道使能
    NVIC_Init(&NVIC_InitStructure); // 根据指定的参数初始化NVIC寄存器

#endif
}

/* 阻塞发送 1 字节，发送完成后返回。 */
void uart4_send(u8 data)
{
    UART4->DR = data;
    while ((UART4->SR & 0x40) == 0)
        ;
}

/* 连续发送指定长度的缓冲区。 */
void uart_putbuff(u8 *buff, int len)
{
    while (len)
    {
        uart4_send(*buff++);
        len--;
    }
}

void vcan_sendware(u8 *wareaddr, int waresize) // 山外发送波形
{
    /*
    u8 num,i;

    #define CMD_WARE     3

  u8 cmdf[2] = {CMD_WARE, ~CMD_WARE};//帧头
  u8 cmdr[2] = {~CMD_WARE, CMD_WARE};//帧尾

  uart_putbuff(cmdf,sizeof(cmdf));

    if(waresize%4==0)
    {
        num=waresize/4;
        for(i=0;i<num;i++)
            uart_putbuff(wareaddr+i*4,4);
    }
    else
        uart_putbuff(wareaddr,waresize);

  uart_putbuff(cmdr,sizeof(cmdr));
  */
    // vofa+发送波形
    float data[8];
    uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7F};
    /*
    data[0] = (float)TargetLeft;
    data[1] = (float)Left_Speed;
    data[2] = (float)TargetRight;
    data[3] = (float)Right_Speed;
    data[4] = g_mpu6050_gyro_z_offset_raw;
    data[5] = g_mpu6050_gyro_z_dps;
    data[6] = g_mpu6050_yaw_deg;
    data[7] = (float)g_mpu6050_id;
    */
    uart_putbuff((uint8_t *)data, sizeof(float) * 8U);
    uart_putbuff(tail, 4U);
}

#endif
