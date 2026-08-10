/*
 * 文件：sys.c
 * 作用：提供中断开关、低功耗等待和主堆栈切换等底层汇编辅助函数。
 * 注意：ARMCC 内联汇编要求每条指令独占一行，不要用 clang-format 重排本文件。
 */

#include "sys.h"

/* 等待中断，CPU 在下一次中断到来前进入低功耗状态。 */
__asm void WFI_SET(void)
{
    WFI
}

/* 关闭可屏蔽中断；Fault 和 NMI 不受影响。 */
__asm void INTX_DISABLE(void)
{
    CPSID I
    BX LR
}

/* 重新允许可屏蔽中断。 */
__asm void INTX_ENABLE(void)
{
    CPSIE I
    BX LR
}

/* 将主堆栈指针 MSP 设置为 addr。 */
__asm void MSR_MSP(u32 addr)
{
    MSR MSP, r0
    BX r14
}
