/**
 * @file    i2c2_bus.h
 * @brief   VET6 板载 I2C2（PB10=SCL / PB11=SDA）：RX8010SJ RTC + ICM 类陀螺仪
 *
 * 这两颗芯片共用 I2C2，原理图只给了 IRQ1/IRQ2 + PE1，没有给器件地址；
 * 本文件提供总线扫描和通用寄存器读写，地址由扫描结果确认。
 * 用软件 I2C（开漏 + 上拉），不占硬件 I2C 外设，也不需要改 .ioc。
 */
#ifndef I2C2_BUS_H
#define I2C2_BUS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void    I2C2_Init(void);

/* 7 位地址；返回 0 表示有 ACK。 */
int     I2C2_Probe(uint8_t addr7);

/* 连续读/写寄存器；返回 0 成功。 */
int     I2C2_ReadReg(uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len);
int     I2C2_WriteReg(uint8_t addr7, uint8_t reg, const uint8_t *buf, uint16_t len);

/* 扫描 0x08~0x77，返回找到的个数；found 可为 0。 */
uint8_t I2C2_Scan(uint8_t *found, uint8_t max);

#ifdef __cplusplus
}
#endif

#endif /* I2C2_BUS_H */