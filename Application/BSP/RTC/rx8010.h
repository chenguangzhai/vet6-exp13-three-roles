/**
 * @file    rx8010.h
 * @brief   RX8010SJ RTC（I2C2 PB10/PB11，7 位地址 0x32）
 */
#ifndef RX8010_H
#define RX8010_H

#include <stdint.h>

typedef struct
{
    uint8_t year;   /* 0~99 */
    uint8_t month;  /* 1~12 */
    uint8_t day;    /* 1~31 */
    uint8_t weekday;/* 0=周日 */
    uint8_t hour;   /* 0~23 */
    uint8_t minute; /* 0~59 */
    uint8_t second; /* 0~59 */
} RX8010_Time;

/* 探测芯片；返回 0 表示找到并可用。 */
uint8_t RX8010_Init(void);

/* 读当前时间；返回 0 成功。 */
uint8_t RX8010_Read(RX8010_Time *t);

/* 写时间；返回 0 成功。 */
uint8_t RX8010_Write(const RX8010_Time *t);

#endif /* RX8010_H */
