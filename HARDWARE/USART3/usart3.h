/* ROS2 串口协议、命令快照和遥测发送接口。 */
#ifndef __USART3_H
#define __USART3_H

#include "sys.h"

#define FRAME_HEADER 0x7B
#define FRAME_TAIL 0x7D
#define RECEIVE_DATA_SIZE 9U
#define SEND_DATA_SIZE 23U
#define USART3_RX_BUFFER_SIZE 128U
#define USART3_TX_BUFFER_SIZE 128U

#define ROS_LINEAR_MAX_MMPS 500
#define ROS_ANGULAR_MAX_MRADPS 1200
#define ROS_COMMAND_TIMEOUT_MS 300U

/*
 * RX: 7B vx/i16 vy/i16 wz/i16 sum[1..6] 7D，9字节。
 * TX: 7B vx/i16 vy/i16 wz/i16 accXYZ gyroXYZ yaw/i16 sum[1..20] 7D，23字节。
 * 所有i16均为有符号大端；vx/vy为mm/s，wz为mrad/s，IMU为原始计数。
 * yaw 单位为0.01°，范围为-18000～18000，对应-180.00°～180.00°。
 */
typedef struct
{
    u8 buffer[SEND_DATA_SIZE];
} SEND_DATA;

typedef struct
{
    u8 buffer[RECEIVE_DATA_SIZE];
} RECEIVE_DATA;

extern RECEIVE_DATA Receive_Data;

void uart3_init(u32 bound);
void USART3_IRQHandler(void);
void USART3_ProcessRx(void);
void ROS_Command_GetSnapshot(short *x_mmps, short *y_mmps, short *z_mradps, u32 *sequence);
void Data_transition(void);
u8 USART3_SEND(void);
u32 USART3_GetRxOverflowCount(void);
u32 USART3_GetTxOverflowCount(void);

#endif
