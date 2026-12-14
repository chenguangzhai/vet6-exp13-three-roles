/**
  * @file    touch.h
  * @brief   VET6 2.4 寸电阻触摸屏（XPT2046 类，软件 SPI）
  *
  * 脚位：CLK=PC8、DIN=PC7、DOUT=PD13、CS2=PD11、PEN=PD10。
  * 与 LCD 共用 SPI 三线，LCD 用 CS1=PD12，触摸用 CS2=PD11。
  */
#ifndef BSP_TOUCH_H
#define BSP_TOUCH_H

#include <stdint.h>

#define TOUCH_W 240u
#define TOUCH_H 320u

typedef struct
{
    uint16_t x;       /* 屏幕坐标，松开时为 0xFFFF */
    uint16_t y;
    uint16_t raw_x;   /* 物理 AD 值 */
    uint16_t raw_y;
    uint8_t  pressed; /* 1=按下 */
} touch_point_t;

void Touch_Init(void);
void Touch_Task(void);
uint8_t Touch_Ready(void);
uint8_t Touch_ScanRaw(uint16_t *x, uint16_t *y);
const touch_point_t *Touch_GetState(void);
void Touch_SetCal(int32_t xfac_1e5, int16_t xoff, int32_t yfac_1e5, int16_t yoff);
void Touch_GetCal(int32_t *xfac_1e5, int16_t *xoff, int32_t *yfac_1e5, int16_t *yoff);

#endif /* BSP_TOUCH_H */
