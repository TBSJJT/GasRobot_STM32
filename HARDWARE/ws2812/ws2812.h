/* WS2812 颜色、时序和灯效接口。 */
#ifndef __WS2812_H
#define __WS2812_H

/* Includes ------------------------------------------------------------------*/
#include "sys.h"

/* Exported types ------------------------------------------------------------*/
typedef struct
{
    u8 R;
    u8 G;
    u8 B;
} RGBColor_TypeDef;

extern RGBColor_TypeDef RED;
extern RGBColor_TypeDef GREEN;
extern RGBColor_TypeDef YELLOW;
extern RGBColor_TypeDef BLUE;
extern RGBColor_TypeDef PURPLE;
extern RGBColor_TypeDef ORANGE;
extern RGBColor_TypeDef PINK;
extern RGBColor_TypeDef SKY;
extern RGBColor_TypeDef BLACK;
extern RGBColor_TypeDef WHITE;
extern RGBColor_TypeDef RED_CHANGE;
extern RGBColor_TypeDef GREEN_CHANGE;
extern RGBColor_TypeDef YELLOW_CHANGE;
extern RGBColor_TypeDef BLUE_CHANGE;
extern RGBColor_TypeDef PURPLE_CHANGE;
extern RGBColor_TypeDef ORANGE_CHANGE;
extern RGBColor_TypeDef PINK_CHANGE;
extern RGBColor_TypeDef SKY_CHANGE;

/* Exported constants --------------------------------------------------------*/
#define Pixel_S1_NUM 4    // 灯珠 RGB数量
#define Pixel_COLOR_NUM 7 // 灯珠 RGB color num
#define CODE0 0xC0        // 0码发送的时间  根据不同的SCK适当调整
#define CODE1 0xF8        // 1码发送的时间
#define RED_BREATH 0x10
#define GREEN_BREATH 0x11
#define YELLOW_BREATH 0x12
#define BLUE_BREATH 0x13
#define PURPLE_BREATH 0x14
#define ORANGE_BREATH 0x15
#define PINK_BREATH 0x16
#define SKY_BREATH 0x17
void WS2812b_Configuration(void);

/* Basic Color Effects -------------------------------------------------------*/
void RGB_RED(u16 Pixel_LEN);
void RGB_GREEN(u16 Pixel_LEN);
void RGB_BLUE(u16 Pixel_LEN);
void RGB_YELLOW(u16 Pixel_LEN);
void RGB_BLACK(u16 Pixel_LEN);
void RGB_WHITE(u16 Pixel_LEN);
void RGB_SKY(u16 Pixel_LEN);
void RGB_ORANGE(u16 Pixel_LEN);
void RGB_PURPLE(u16 Pixel_LEN);
void RGB_Breathing(u16 Pixel_LEN, u8 mode);
void RGB_Marquee(u16 Pixel_LEN, u8 frequency, u8 mode);

/* Complicated Color Effects -------------------------------------------------*/
void rainbowCycle(u8 Pixel_LEN);

#endif /* __WS2812_H */

/************************************* (C) COPYRIGHT 2019 @曼珠沙华
 * **********************************************/
/*********************************************   END OF FILE
 * ***************************************************/
