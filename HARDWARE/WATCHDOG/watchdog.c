/* 文件：watchdog.c；作用：配置并喂养独立看门狗，防止主循环失控。 */

#include "watchdog.h"

/* LSI约32 kHz，64分频、重装1000，超时约2 s。 */
void Watchdog_Init(void)
{
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(1000);
    IWDG_ReloadCounter();
    IWDG_Enable();
}

void Watchdog_Feed(void)
{
    IWDG_ReloadCounter();
}
