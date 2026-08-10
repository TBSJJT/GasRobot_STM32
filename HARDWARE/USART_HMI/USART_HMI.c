/* 文件：USART_HMI.c；作用：与串口触摸屏通信并封装页面/控件指令。 */

#include "USART_HMI.h"

#if EN_USART2_RX                  // 如果使能了接收
u8 USART_RX_BUF2[USART_REC_LEN2]; // 接收缓冲,最大USART_REC_LEN个字节.
u16 USART_RX_STA2 = 1;            // 接收状态标记

void uart2_init(u32 bound) // 串口2初始化函数
{
    // GPIO端口设置
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);  // 使能GPIOD时钟
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE); // 使能USART2时钟

    // 串口2对应引脚复用映射
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource5, GPIO_AF_USART2); // PD5
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource6, GPIO_AF_USART2); // PD5

    // USART2端口配置
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_6; // PD5,PD6
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;           // 复用功能
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;      // 速度50MHz
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;         // 推挽复用输出
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;           // 上拉
    GPIO_Init(GPIOD, &GPIO_InitStructure);                 // 初始化PD5,PD6

    // USART2 初始化设置
    USART_InitStructure.USART_BaudRate = bound;                 // 波特率设置
    USART_InitStructure.USART_WordLength = USART_WordLength_8b; // 字长为8位数据格式
    USART_InitStructure.USART_StopBits = USART_StopBits_1;      // 一个停止位
    USART_InitStructure.USART_Parity = USART_Parity_No;         // 无奇偶校验位
    USART_InitStructure.USART_HardwareFlowControl =
        USART_HardwareFlowControl_None;                             // 无硬件数据流控制
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx; // 收发模式
    USART_Init(USART2, &USART_InitStructure);                       // 初始化串口2

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE); // 开启相关中断

    // Usart2 NVIC 配置
    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;         // 串口2中断通道
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0; // 抢占优先级3
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;        // 子优先级3
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;           // IRQ通道使能
    NVIC_Init(&NVIC_InitStructure); // 根据指定的参数初始化VIC寄存器

    USART_Cmd(USART2, ENABLE); // 使能串口2
}

u8 RX_BUF2[8];
/****************串口屏数据接收******************/

void USART2_IRQHandler(void) // 串口2中断服务程序
{
    u8 Res;
    u8 t;
    static u8 i = 0;
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET) // 接收到数据了
    {
        Res = USART_ReceiveData(USART2); //(USART2->DR);	//读取接收到的数据
        t = Res;
        Res_Flag = 1;
        if (HMI_Res != t)
        {
            HMI_Res = t;
        }
        if ((USART_RX_STA2 == 1 & Res == 0x71) | (i == 8))
            i = 0;
        USART_RX_BUF2[i++] = Res;
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
}
#endif

/**************串口屏控制函数*********************/

/*操纵数字类控件*/
void HMI_Cell_Con(char *Cell, char *Fac, u32 Number)
{
    HMISends(Cell);
    HMISends(".");
    HMISends(Fac);
    HMISends("=");
    HMISend_num(Number);
    HMISendb(0xFF);
}

/*操纵曲线控件*/
void HMI_Curve(u8 Obj, u8 CH, u8 Val)
{
    HMISends("add ");
    HMISend_num(Obj);
    HMISends(",");
    HMISend_num(CH);
    HMISends(",");
    HMISend_num(Val);
    HMISendb(0xFF);
}

/*操纵音频控件*/
void HMI_Music(u8 Obj, u8 CH, u8 Val)
{
    HMISends("play ");
    HMISend_num(Obj);
    HMISends(",");
    HMISend_num(CH);
    HMISends(",");
    HMISend_num(Val);
    HMISendb(0xFF);
}

/*************(*****基本函数*********************/
/*调用以下三个函数即可实现串口屏控件控制全部操作*/

/*************字符串发送函数******************/
void HMISends(char *buf1) // 字符串发送函数
{
    u8 i = 0;
    while (1)
    {
        if (buf1[i] != 0)
        {
            USART_SendData(USART2, buf1[i]); // 发送一个字节
            while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
            {
            }; // 等待发送结束
            i++;
        }
        else
            return;
    }
}

/**********结束符（起始符）发送函数*****************/
void HMISendb(u8 k)
{
    u8 i;
    for (i = 0; i < 3; i++)
    {
        if (k != 0)
        {
            USART_SendData(USART2, k); // 发送一个字节
            while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
            {
            }; // 等待发送结束
        }
        else
            return;
    }
}

/**************数字（字符）发送函数*************/
void HMISend_num(u32 k)
{
    u8 i = 0;
    u8 NumStr[8];
    if (k == 0) //"0"是个特殊的数字
    {
        USART_SendData(USART2, '0');
        while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
        {
        };
    }
    while (k != 0) // 字符转换
    {
        i++;
        NumStr[i] = k % 10 + '0';
        k /= 10;
    }
    while (i != 0) // 发送
    {
        USART_SendData(USART2, NumStr[i]); // 发送一个字节
        while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)
        {
        }; // 等待发送结束
        i--;
    }
}
