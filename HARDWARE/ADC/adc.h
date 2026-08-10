/* 电池 ADC 通道、分压参数和电压读取接口。 */
#ifndef __ADC_H
#define __ADC_H

#include "sys.h"

/* PA4/ADC1_IN4：VIN--33k--PA4--10k--GND。 */
#define BATTERY_ADC_CHANNEL ADC_Channel_4
#define BATTERY_ADC_REFERENCE_MV 3300U
#define BATTERY_DIVIDER_R_HIGH_KOHM 33.0f
#define BATTERY_DIVIDER_R_LOW_KOHM 10.0f
#define BATTERY_DIVIDER_RATIO                                                                      \
    ((BATTERY_DIVIDER_R_HIGH_KOHM + BATTERY_DIVIDER_R_LOW_KOHM) / BATTERY_DIVIDER_R_LOW_KOHM)
#define BATTERY_ADC_FILTER_SAMPLES 16U

void Battery_ADC_Init(void);
void Battery_ADC_Update(void);
u16 Battery_GetVoltageMv(void);

#endif
