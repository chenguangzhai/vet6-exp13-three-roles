/**
 * @file    w5500.h
 * @brief   VET6 板载 W5500 类 SPI 以太网（PA4~PA7 + PC4/PC5，软件 SPI）
 *
 * 脚位：CS=PA4、CLK=PA5、MISO=PA6、MOSI=PA7、INT=PC4、RST=PC5。
 * 本文件只做“能不能认到芯片 + 寄存器读写 + 收发缓冲读写”；
 * TCP/UDP  socket 状态机属于网络协议层，等硬件确认后再加（避免现在写死）。
 */
#ifndef W5500_H
#define W5500_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 返回 0：VERSIONR=0x04；-1：读不到/不是 W5500。 */
int      W5500_Init(void);
uint8_t  W5500_Version(void);

uint8_t  W5500_Read8(uint16_t addr, uint8_t bsb);
uint16_t W5500_Read16(uint16_t addr, uint8_t bsb);
void     W5500_Write8(uint16_t addr, uint8_t bsb, uint8_t value);
void     W5500_Write16(uint16_t addr, uint8_t bsb, uint16_t value);

/* 连续读/写；bsb 用 W5500_BSB_*。 */
void     W5500_ReadBuf(uint16_t addr, uint8_t bsb, uint8_t *buf, uint16_t len);
void     W5500_WriteBuf(uint16_t addr, uint8_t bsb, const uint8_t *buf, uint16_t len);

/* 块选择：通用寄存器 / socket n 寄存器 / TX 缓冲 / RX 缓冲。 */
#define W5500_BSB_COMMON   0x00u
#define W5500_BSB_SOCKET(n) (uint8_t)(0x08u + ((n) * 4u))
#define W5500_BSB_TX(n)     (uint8_t)(0x10u + ((n) * 4u))
#define W5500_BSB_RX(n)     (uint8_t)(0x18u + ((n) * 4u))

#ifdef __cplusplus
}
#endif

#endif /* W5500_H */