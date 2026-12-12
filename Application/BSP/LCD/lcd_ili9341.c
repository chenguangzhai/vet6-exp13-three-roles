/**
 * @file    lcd_ili9341.c
 * @brief   ILI9341 软件 SPI（PC6/PC7/PC8 + PD10~PD15）
 */
#include "lcd_ili9341.h"
#include "main.h"
#include "board.h"

#define LCD_RES_PORT   GPIOC
#define LCD_RES_PIN    GPIO_PIN_6
#define LCD_MOSI_PORT  GPIOC
#define LCD_MOSI_PIN   GPIO_PIN_7
#define LCD_CLK_PORT   GPIOC
#define LCD_CLK_PIN    GPIO_PIN_8

#define LCD_CS1_PORT   GPIOD
#define LCD_CS1_PIN    GPIO_PIN_12
#define LCD_CS2_PORT   GPIOD
#define LCD_CS2_PIN    GPIO_PIN_11
#define LCD_DC_PORT    GPIOD
#define LCD_DC_PIN     GPIO_PIN_15
#define LCD_BLK_PORT   GPIOD
#define LCD_BLK_PIN    GPIO_PIN_14
#define LCD_PEN_PORT   GPIOD
#define LCD_PEN_PIN    GPIO_PIN_10
#define LCD_MISO_PORT  GPIOD
#define LCD_MISO_PIN   GPIO_PIN_13

#define LCD_CS_LOW()   HAL_GPIO_WritePin(LCD_CS1_PORT, LCD_CS1_PIN, GPIO_PIN_RESET)
#define LCD_CS_HIGH()  HAL_GPIO_WritePin(LCD_CS1_PORT, LCD_CS1_PIN, GPIO_PIN_SET)
#define LCD_DC_CMD()   HAL_GPIO_WritePin(LCD_DC_PORT, LCD_DC_PIN, GPIO_PIN_RESET)
#define LCD_DC_DATA()  HAL_GPIO_WritePin(LCD_DC_PORT, LCD_DC_PIN, GPIO_PIN_SET)
#define LCD_CLK_LOW()  HAL_GPIO_WritePin(LCD_CLK_PORT, LCD_CLK_PIN, GPIO_PIN_RESET)
#define LCD_CLK_HIGH() HAL_GPIO_WritePin(LCD_CLK_PORT, LCD_CLK_PIN, GPIO_PIN_SET)
#define LCD_MOSI(v)    HAL_GPIO_WritePin(LCD_MOSI_PORT, LCD_MOSI_PIN, (v) ? GPIO_PIN_SET : GPIO_PIN_RESET)

static void lcd_spi_byte(uint8_t value)
{
    for (uint8_t i = 0; i < 8; i++)
    {
        LCD_MOSI(value & 0x80u);
        value <<= 1;
        LCD_CLK_HIGH();
        LCD_CLK_LOW();
    }
}

static void lcd_cmd(uint8_t cmd)
{
    LCD_DC_CMD();
    lcd_spi_byte(cmd);
}

static void lcd_data(uint8_t data)
{
    LCD_DC_DATA();
    lcd_spi_byte(data);
}

static void lcd_cmd_data(uint8_t cmd, const uint8_t *data, uint16_t len)
{
    lcd_cmd(cmd);
    for (uint16_t i = 0; i < len; i++)
    {
        lcd_data(data[i]);
    }
}

static void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t d[4];

    d[0] = (uint8_t)(x0 >> 8); d[1] = (uint8_t)x0;
    d[2] = (uint8_t)(x1 >> 8); d[3] = (uint8_t)x1;
    lcd_cmd_data(0x2Au, d, 4);

    d[0] = (uint8_t)(y0 >> 8); d[1] = (uint8_t)y0;
    d[2] = (uint8_t)(y1 >> 8); d[3] = (uint8_t)y1;
    lcd_cmd_data(0x2Bu, d, 4);
}

void LCD_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    LCD_CS_HIGH();
    LCD_CLK_LOW();
    HAL_GPIO_WritePin(LCD_CS2_PORT, LCD_CS2_PIN, GPIO_PIN_SET);

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = LCD_RES_PIN | LCD_MOSI_PIN | LCD_CLK_PIN;
    HAL_GPIO_Init(GPIOC, &gpio);
    gpio.Pin = LCD_CS1_PIN | LCD_CS2_PIN | LCD_DC_PIN | LCD_BLK_PIN;
    HAL_GPIO_Init(GPIOD, &gpio);

    gpio.Pin = LCD_PEN_PIN | LCD_MISO_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOD, &gpio);

    /* 与官方 13-LCD 例程一致的硬件复位时序 */
    HAL_GPIO_WritePin(LCD_RES_PORT, LCD_RES_PIN, GPIO_PIN_RESET);
    Delay_Ms(100);
    HAL_GPIO_WritePin(LCD_RES_PORT, LCD_RES_PIN, GPIO_PIN_SET);
    Delay_Ms(100);
    HAL_GPIO_WritePin(LCD_BLK_PORT, LCD_BLK_PIN, GPIO_PIN_SET);
    Delay_Ms(100);

    LCD_CS_LOW();

    lcd_cmd(0x11); /* sleep out */
    Delay_Ms(120);

    {
        static const uint8_t cf[]  = {0x00, 0xC1, 0x30};
        static const uint8_t ed[]  = {0x64, 0x03, 0x12, 0x81};
        static const uint8_t e8[]  = {0x85, 0x00, 0x79};
        static const uint8_t cb[]  = {0x39, 0x2C, 0x00, 0x34, 0x02};
        static const uint8_t f7[]  = {0x20};
        static const uint8_t ea[]  = {0x00, 0x00};
        static const uint8_t c0[]  = {0x1D};
        static const uint8_t c1[]  = {0x12};
        static const uint8_t c5[]  = {0x33, 0x3F};
        static const uint8_t c7[]  = {0x92};
        static const uint8_t mad[] = {0x08}; /* 竖屏 240x320，BGR */
        static const uint8_t pix[] = {0x55};
        static const uint8_t b1[]  = {0x00, 0x12};
        static const uint8_t b6[]  = {0x0A, 0xA2};
        static const uint8_t b44[] = {0x02};
        static const uint8_t f2[]  = {0x00};
        static const uint8_t g26[] = {0x01};
        static const uint8_t gp[]  = {
            0x0F, 0x22, 0x1C, 0x1B, 0x08, 0x0F, 0x48, 0xB8,
            0x34, 0x05, 0x0C, 0x09, 0x0F, 0x07, 0x00,
        };
        static const uint8_t gn[]  = {
            0x00, 0x23, 0x24, 0x07, 0x10, 0x07, 0x38, 0x47,
            0x4B, 0x0A, 0x13, 0x06, 0x30, 0x38, 0x0F,
        };

        lcd_cmd_data(0xCFu, cf, sizeof(cf));
        lcd_cmd_data(0xEDu, ed, sizeof(ed));
        lcd_cmd_data(0xE8u, e8, sizeof(e8));
        lcd_cmd_data(0xCBu, cb, sizeof(cb));
        lcd_cmd_data(0xF7u, f7, sizeof(f7));
        lcd_cmd_data(0xEAu, ea, sizeof(ea));
        lcd_cmd_data(0xC0u, c0, sizeof(c0));
        lcd_cmd_data(0xC1u, c1, sizeof(c1));
        lcd_cmd_data(0xC5u, c5, sizeof(c5));
        lcd_cmd_data(0xC7u, c7, sizeof(c7));
        lcd_cmd_data(0x3Au, pix, sizeof(pix));
        lcd_cmd_data(0x36u, mad, sizeof(mad));
        lcd_cmd_data(0xB1u, b1, sizeof(b1));
        lcd_cmd_data(0xB6u, b6, sizeof(b6));
        lcd_cmd_data(0x44u, b44, sizeof(b44));
        lcd_cmd_data(0xF2u, f2, sizeof(f2));
        lcd_cmd_data(0x26u, g26, sizeof(g26));
        lcd_cmd_data(0xE0u, gp, sizeof(gp));
        lcd_cmd_data(0xE1u, gn, sizeof(gn));
    }

    lcd_cmd(0x29); /* display on */
    Delay_Ms(20);
    LCD_CS_HIGH();
}

void LCD_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    uint16_t x1 = (uint16_t)(x + w - 1u);
    uint16_t y1 = (uint16_t)(y + h - 1u);
    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)color;

    if (w == 0 || h == 0 || x >= LCD_W || y >= LCD_H)
    {
        return;
    }
    if (x1 >= LCD_W) x1 = LCD_W - 1u;
    if (y1 >= LCD_H) y1 = LCD_H - 1u;

    LCD_CS_LOW();
    lcd_set_window(x, y, x1, y1);
    lcd_cmd(0x2Cu); /* memory write */
    LCD_DC_DATA();

    for (uint32_t n = (uint32_t)(x1 - x + 1u) * (uint32_t)(y1 - y + 1u); n > 0; n--)
    {
        lcd_spi_byte(hi);
        lcd_spi_byte(lo);
    }
    LCD_CS_HIGH();
}

void LCD_Fill(uint16_t color)
{
    LCD_FillRect(0, 0, LCD_W, LCD_H, color);
}

void LCD_DrawPixel(uint16_t x, uint16_t y, uint16_t color)
{
    LCD_FillRect(x, y, 1, 1, color);
}