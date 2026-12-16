/* ROS2 串口协议 v2（纯 v2 二进制 CRC16 协议：12B 控制帧 + 100 Hz 54B 遥测帧）。 */
#ifndef __USART3_H
#define __USART3_H

#include "sys.h"

#define USART3_BAUDRATE 230400U

#define V2_HEAD0 0xAAU
#define V2_HEAD1 0x55U

#define V2_TYPE_TELEMETRY 0x01U /* STM32 -> ROS2: 100 Hz 54 字节遥测帧 */
#define V2_TYPE_CMD_TWIST 0x10U /* ROS2 -> STM32: 12 字节 (vx_mmps, wz_mradps) */
#define V2_TYPE_CMD_WHEEL 0x11U /* ROS2 -> STM32: 12 字节 (v_left_mmps, v_right_mmps) */

#define V2_TELEMETRY_PAYLOAD_LEN 48U
#define V2_TELEMETRY_FRAME_SIZE 54U

#define V2_CMD_PAYLOAD_LEN 6U
#define V2_CMD_FRAME_SIZE 12U

/* 环形缓冲区大小（必须为 2 的幂） */
#define USART3_RX_BUFFER_SIZE 256U
#define USART3_TX_BUFFER_SIZE 512U

/* 速度安全限幅 */
#define ROS_LINEAR_MAX_MMPS 1200
#define ROS_ANGULAR_MAX_MRADPS 4000
#define ROS_COMMAND_TIMEOUT_MS 300U

#define ROS_CMD_MODE_TWIST 0U
#define ROS_CMD_MODE_WHEEL 1U

typedef struct
{
    u8 mode;         /* ROS_CMD_MODE_TWIST 或 ROS_CMD_MODE_WHEEL */
    short vx_mmps;   /* Twist 模式线速度 mm/s（前进为正） */
    short wz_mradps; /* Twist 模式角速度 mrad/s（左转逆时针为正） */
    short vl_mmps;   /* Wheel 模式左侧目标线速度 mm/s（前进为正） */
    short vr_mmps;   /* Wheel 模式右侧目标线速度 mm/s（前进为正） */
    u32 sequence;    /* 有效帧递增序号 */
} ROS_CommandSnapshot;

u16 CRC16_Modbus(const u8 *data, u16 length);
void uart3_init(u32 bound);
void USART3_IRQHandler(void);
void USART3_ProcessRx(void);
void ROS_Command_GetSnapshot(ROS_CommandSnapshot *out);
void USART3_SetCmdActiveFlag(u8 active);
void USART3_BuildTelemetryFrame(void);
u8 USART3_QueueTelemetryFrame(void);
u32 USART3_GetRxOverflowCount(void);
u32 USART3_GetTxOverflowCount(void);
u32 USART3_GetRxCrcErrorCount(void);

#endif
