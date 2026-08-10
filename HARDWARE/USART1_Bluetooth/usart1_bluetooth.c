/* 文件：usart1_bluetooth.c；作用：接收蓝牙遥控字符并更新底盘控制指令。 */

#include "usart1_bluetooth.h"
u8 Usart1_Receive;
volatile u8 Usart1_control_flag = 0;
//////////////////////////////////////////////////////////////////////////////////
// 如果使用ucos,则包括下面的头文件即可.
#if SYSTEM_SUPPORT_OS
#include "includes.h" //ucos 使用
#endif
//////////////////////////////////////////////////////////////////
// 加入以下代码,支持printf函数,而不需要选择use MicroLIB
#if 1
#pragma import(__use_no_semihosting)
// 标准库需要的支持函数
struct __FILE
{
    int handle;
};

FILE __stdout;
// 定义_sys_exit()以避免使用半主机模式
void _sys_exit(int x)
{
    x = x;
}
// 重定义fputc函数
int fputc(int ch, FILE *f)
{
    while ((UART4->SR & 0X40) == 0)
        ; // 循环发送,直到发送完毕
    UART4->DR = (u8)ch;
    return ch;
}
#endif

#if EN_USART1_RX // 如果使能了接收
// 串口1中断服务程序
// 注意,读取USARTx->SR能避免莫名其妙的错误
u8 USART_RX_BUF1[USART_REC_LEN1]; // 接收缓冲,最大USART_REC_LEN个字节.
// 接收状态
// bit15，	接收完成标志
// bit14，	接收到0x0d
// bit13~0，	接收到的有效字节数目
u16 USART_RX_STA1 = 0; // 接收状态标记

void uart1_init(u32 bound)
{
    // GPIO端口设置
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);  // 使能GPIOA时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE); // 使能USART3时钟

    // 串口1对应引脚复用映射
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);

    // USART1端口配置
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;      // 复用功能
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz; // 速度50MHz
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;    // 推挽复用输出
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;      // 上拉
    GPIO_Init(GPIOA, &GPIO_InitStructure);            // 初始化PD9，PD10

    // USART1 初始化设置
    USART_InitStructure.USART_BaudRate = bound;                 // 波特率设置
    USART_InitStructure.USART_WordLength = USART_WordLength_8b; // 字长为8位数据格式
    USART_InitStructure.USART_StopBits = USART_StopBits_1;      // 一个停止位
    USART_InitStructure.USART_Parity = USART_Parity_No;         // 无奇偶校验位
    USART_InitStructure.USART_HardwareFlowControl =
        USART_HardwareFlowControl_None;                             // 无硬件数据流控制
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx; // 收发模式
    USART_Init(USART1, &USART_InitStructure);                       // 初始化串口1
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);                  // 开启串口接受中断
    USART_Cmd(USART1, ENABLE);                                      // 使能串口1

#if EN_USART1_RX
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE); // 开启相关中断

    // Usart1 NVIC 配置
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;         // 串口1中断通道
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0; // 抢占优先级1
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;        // 子优先级1
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;           // IRQ通道使能
    NVIC_Init(&NVIC_InitStructure); // 根据指定的参数初始化VIC寄存器、

#endif
}

void USART1_IRQHandler(void)
{

    if (USART1->SR & (1 << 5)) // 接收到数据
    {
        static int uart_receive = 0; // 蓝牙接收相关变量
        static u8 Flag_PID, i, j, Receive[50];
        static float Data;
        uart_receive = USART_ReceiveData(USART1);
        Usart1_Receive = uart_receive;

        if (Usart1_Receive == 0x7B)
            Flag_PID = 1; // APP参数指令起始位
        if (Usart1_Receive == 0x7D)
            Flag_PID = 2; // APP参数指令停止位

        if (Flag_PID == 1) // 采集数据
        {
            Receive[i] = Usart1_Receive;
            i++;
        }
        if (Flag_PID == 2) // 分析数据
        {
            if (Receive[1] != 0x23)
            {
                for (j = i; j >= 4; j--)
                {
                    Data += (Receive[j - 1] - 48) * pow(10, i - j);
                }
                switch (Receive[1])
                {
                case 0x30:
                    break; // 速度调控
                case 0x31:
                    break; // 角度调控
                case 0x32:
                    break;
                case 0x33:
                    break;
                case 0x34:
                    break;
                case 0x35:
                    break;
                case 0x36:
                    break; // 预留
                case 0x37:
                    break; // 预留
                case 0x38:
                    break; // 预留
                }
            }
            Flag_PID = 0;
            i = 0;
            j = 0;
            Data = 0;
            //					 memset(Receive, 0, sizeof(u8)*50);//数组清零
        }

        if (Usart1_Receive == 97)
            LED0 = !LED0; // a
        else if (Usart1_Receive == 98)
            LED1 = !LED1; // b
        else if (Usart1_Receive == 99)
            BEEP = !BEEP; // c
        else if (Usart1_Receive == 90)
            Usart1_control_flag = 0; // Z = 停止
        else if (Usart1_Receive == 65)
            Usart1_control_flag = 1; // A = 前进
        else if (Usart1_Receive == 66)
            Usart1_control_flag = 2; // B = 右上45°
        else if (Usart1_Receive == 67)
            Usart1_control_flag = 3; // C = 右移
        else if (Usart1_Receive == 68)
            Usart1_control_flag = 4; // D = 右下45°
        else if (Usart1_Receive == 69)
            Usart1_control_flag = 5; // E = 后退
        else if (Usart1_Receive == 70)
            Usart1_control_flag = 6; // F = 左下45°
        else if (Usart1_Receive == 71)
            Usart1_control_flag = 7; // G = 左移
        else if (Usart1_Receive == 72)
            Usart1_control_flag = 8; // H = 左上45°
        else if (Usart1_Receive == 73)
            Usart1_control_flag = 9; // I = 左转
        else if (Usart1_Receive == 74)
            Usart1_control_flag = 10; // J = 右转
        else if (Usart1_Receive == 88)
        {
            if (Bluetooth_Speed_Level < 4)
                Bluetooth_Speed_Level++;
        } // X 加速
        else if (Usart1_Receive == 89)
        {
            if (Bluetooth_Speed_Level > 0)
                Bluetooth_Speed_Level--;
        } // Y 减速
        else
        {
            Usart1_control_flag = 0;
        }
    }
}

#endif
