/**
 * @file    w25q16.h
 * @brief   VET6 板载 W25Q16JV SPI Flash（PB12~PB15，软件 SPI）
 *
 * 脚位：CS=PB12、CLK=PB13、MOSI=PB14、MISO=PB15。
 * 用软件 SPI（mode 0）而不是硬件 SPI2：避免再改 .ioc 重新生成、也避免
 * 与调试口的 SWD 配置纠缠；读写速度约 1MHz，够存参数/字库。
 */
#ifndef W25Q16_H
#define W25Q16_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 返回 0 成功；-1 表示 JEDEC ID 不是 Winbond W25Q16（0xEF4015）。 */
int  W25Q16_Init(void);
uint32_t W25Q16_JedecId(void);

/* 读：addr 为 24 位字节地址，len 不要跨 256 字节页（跨页由调用者拆）。 */
int  W25Q16_Read(uint32_t addr, uint8_t *buf, uint32_t len);

/* 写：会自动 Write Enable + 轮询 BUSY；要求同页，跨页由调用者拆。 */
int  W25Q16_WritePage(uint32_t addr, const uint8_t *buf, uint32_t len);

/* 擦除 4KB 扇区（addr 低 12 位会被忽略）。 */
int  W25Q16_EraseSector(uint32_t addr);

/* 擦除整片（约 2~5 秒，阻塞）。 */
int  W25Q16_EraseChip(void);

#ifdef __cplusplus
}
#endif

#endif /* W25Q16_H */
