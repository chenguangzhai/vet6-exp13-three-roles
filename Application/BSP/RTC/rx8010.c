/**
 * @file    rx8010.c
 * @brief   RX8010SJ RTC 驱动（软件 I2C2）
 *
 * 寄存器沿用官方 15-RX8010SJ_RTC读写实验：
 *   0x10~0x16 = 秒/分/时/周/日/月/年，BCD；0x1F = 控制寄存器。
 *   写时间前 CTRL=0x40（停止计数），写完回 0x00。
 */
#include "rx8010.h"
#include "i2c2_bus.h"

#define RX8010_ADDR7       0x32u
#define RX8010_REG_SEC     0x10u
#define RX8010_REG_CTRL    0x1Fu

static uint8_t bcd2bin(uint8_t v)
{
    return (uint8_t)(((v >> 4) * 10u) + (v & 0x0Fu));
}

static uint8_t bin2bcd(uint8_t v)
{
    return (uint8_t)(((v / 10u) << 4) | (v % 10u));
}

/* 与官方 RTC_Cal_Week 相同：返回 0=周日 */
static uint8_t calc_weekday(uint16_t year, uint8_t month, uint8_t day)
{
    uint8_t weekday;

    if (month == 1u || month == 2u)
    {
        month = (uint8_t)(month + 12u);
        year--;
    }
    weekday = (uint8_t)((day + 2u * month + 3u * (month + 1u) / 5u +
                         year + year / 4u - year / 100u + year / 400u) % 7u + 1u);
    if (weekday == 7u)
    {
        weekday = 0u;
    }
    return weekday;
}

uint8_t RX8010_Init(void)
{
    return (I2C2_Probe(RX8010_ADDR7) == 0) ? 0u : 1u;
}

uint8_t RX8010_Read(RX8010_Time *t)
{
    uint8_t b[7];

    if (t == 0)
    {
        return 1u;
    }
    if (I2C2_ReadReg(RX8010_ADDR7, RX8010_REG_SEC, b, sizeof(b)) != 0)
    {
        return 1u;
    }

    t->second  = bcd2bin(b[0] & 0x7Fu);
    t->minute  = bcd2bin(b[1] & 0x7Fu);
    t->hour    = bcd2bin(b[2] & 0x3Fu);
    /* 0x13 是 one-hot 位图：bit0=周日 … bit6=周六（例程 RX8010SJ.c:258-270 逐位扫）。
       以前写成 b[3]&0x07 当二进制数，周三之后全错。 */
    t->weekday = 0xFFu;
    {
        uint8_t i;
        for (i = 0u; i < 7u; i++)
        {
            if ((b[3] & (uint8_t)(1u << i)) != 0u)
            {
                t->weekday = i;
                break;
            }
        }
    }
    t->day     = bcd2bin(b[4] & 0x3Fu);
    t->month   = bcd2bin(b[5] & 0x1Fu);
    t->year    = bcd2bin(b[6]);
    return 0u;
}

uint8_t RX8010_Write(const RX8010_Time *t)
{
    uint8_t b[7];
    uint8_t ctrl = 0x40u;

    if (t == 0)
    {
        return 1u;
    }

    b[0] = bin2bcd(t->second) & 0x7Fu;
    b[1] = bin2bcd(t->minute) & 0x7Fu;
    b[2] = bin2bcd(t->hour) & 0x3Fu;
    b[3] = (uint8_t)(1u << calc_weekday((uint16_t)(2000u + t->year), t->month, t->day));
    b[4] = bin2bcd(t->day) & 0x3Fu;
    b[5] = bin2bcd(t->month) & 0x1Fu;
    b[6] = bin2bcd(t->year);

    if (I2C2_WriteReg(RX8010_ADDR7, RX8010_REG_CTRL, &ctrl, 1) != 0)
    {
        return 1u;
    }
    if (I2C2_WriteReg(RX8010_ADDR7, RX8010_REG_SEC, b, sizeof(b)) != 0)
    {
        return 1u;
    }
    ctrl = 0x00u;
    return (I2C2_WriteReg(RX8010_ADDR7, RX8010_REG_CTRL, &ctrl, 1) == 0) ? 0u : 1u;
}
