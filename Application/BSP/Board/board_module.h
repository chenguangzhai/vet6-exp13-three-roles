/**
 * @file    board_module.h
 * @brief   VET6 板载模块的通道选择与复位（PB0/PB1/PB2 + PE7~PE12）
 *
 * 三组二选一：
 *   PB0 = WIFI/BLE_EN   ：WiFi(ESP-12F) / 蓝牙(RC6621A)
 *   PB1 = ZIGBEE/LORA_EN：LoRa(255mesh) / ZigBee(E18)
 *   PB2 = 4G/NB_EN      ：4G(EC600M) / NB-IoT
 *
 * 原理图只给了网络名，没有给 EN 的有效电平真值表；下面按“高=后一个模块”
 * 的常见接法实现，第一次上板必须用万用表/实测确认，不对就改 Board_ModuleSelect。
 */
#ifndef BOARD_MODULE_H
#define BOARD_MODULE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    BOARD_MODULE_WIFI = 0,
    BOARD_MODULE_BLE,
    BOARD_MODULE_LORA,
    BOARD_MODULE_ZIGBEE,
    BOARD_MODULE_4G,
    BOARD_MODULE_NB,
} BoardModule_t;

/* 只改选择脚，不复位。 */
void Board_ModuleSelect(BoardModule_t module);

/* 拉低对应 RESET 脚 10ms 再拉高；PE11(4G_RST) 用 main.h 里手写的 RST_4G。 */
void Board_ModuleReset(BoardModule_t module);

/* 把三组选择脚都恢复到安全默认：WiFi / LoRa / 4G，全部复位脚为高。 */
void Board_ModuleSafeDefault(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_MODULE_H */
