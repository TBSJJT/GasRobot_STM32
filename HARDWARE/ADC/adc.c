/* 文件：adc.c；作用：采集 PA4 电池分压并计算滤波后的电池电压。 */

#include "adc.h"

static u16 battery_voltage_mv;

static u16 ADC_ReadAverage(u8 channel, u8 samples)
{
    u32 sum = 0;
    u8 i;

    for (i = 0; i < samples; i++)
    {
        ADC_RegularChannelConfig(ADC1, channel, 1, ADC_SampleTime_480Cycles);
        ADC_SoftwareStartConv(ADC1);
        while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET)
        {
        }
        sum += ADC_GetConversionValue(ADC1);
    }
    return (u16)(sum / samples);
}

void Battery_ADC_Init(void)
{
    GPIO_InitTypeDef gpio;
    ADC_CommonInitTypeDef common;
    ADC_InitTypeDef adc;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_4;
    gpio.GPIO_Mode = GPIO_Mode_AN;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);

    ADC_CommonStructInit(&common);
    common.ADC_Mode = ADC_Mode_Independent;
    common.ADC_Prescaler = ADC_Prescaler_Div4;
    common.ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled;
    common.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;
    ADC_CommonInit(&common);

    ADC_StructInit(&adc);
    adc.ADC_Resolution = ADC_Resolution_12b;
    adc.ADC_DataAlign = ADC_DataAlign_Right;
    adc.ADC_NbrOfConversion = 1;
    ADC_Init(ADC1, &adc);
    ADC_Cmd(ADC1, ENABLE);
}

void Battery_ADC_Update(void)
{
    u16 raw = ADC_ReadAverage(BATTERY_ADC_CHANNEL, BATTERY_ADC_FILTER_SAMPLES);
    float pin_mv = (float)raw * BATTERY_ADC_REFERENCE_MV / 4095.0f;
    float voltage_mv = pin_mv * BATTERY_DIVIDER_RATIO;

    if (voltage_mv > 65535.0f)
        voltage_mv = 65535.0f;
    battery_voltage_mv = (u16)(voltage_mv + 0.5f); // 四舍五入取整
}

u16 Battery_GetVoltageMv(void)
{
    return battery_voltage_mv;
}
