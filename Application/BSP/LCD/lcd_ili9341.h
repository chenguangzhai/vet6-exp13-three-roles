/**
 * @file    lcd_ili9341.h
 * @brief   VET6 2.4 寸 8P SPI LCD（ILI9341 类，软件 SPI）
 *
 * 脚位：RES=PC6、MOSI=PC7、CLK=PC8、CS1=PD12、DC=PD15、
 *       BLK=PD14、PEN=PD10（触摸中断）、MISO=PD13。
 * CS2=PD11 归触摸驱动所有，本驱动不再拉它。
 * 原理图只写“2.4 寸 8P + 触摸”，未写控制器型号；按最常见的 ILI9341
 * 初始化序列实现。若上板花屏/不亮，先确认控制器（ST7735/ILI9341）。
 */
#ifndef LCD_ILI9341_H
#define LCD_ILI9341_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LCD_W 240u
#define LCD_H 320u

/* 常用色（RGB565）。 */
#define LCD_BLACK   0x0000u
#define LCD_WHITE   0xFFFFu
#define LCD_RED     0xF800u
#define LCD_GREEN   0x07E0u
#define LCD_BLUE    0x001Fu
#define LCD_YELLOW  0xFFE0u

void LCD_Init(void);
void LCD_Fill(uint16_t color);
void LCD_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void LCD_DrawPixel(uint16_t x, uint16_t y, uint16_t color);

#ifdef __cplusplus
}
#endif

#endif /* LCD_ILI9341_H */
