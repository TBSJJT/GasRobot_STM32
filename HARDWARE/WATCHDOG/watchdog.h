/* 独立看门狗初始化与喂狗接口。 */
#ifndef __WATCHDOG_H
#define __WATCHDOG_H

#include "sys.h"

void Watchdog_Init(void);
void Watchdog_Feed(void);

#endif
