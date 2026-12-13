/**
  * @file    ble.h
  * @brief   VET6 板载蓝牙模块（RC6621A 类，USART2 + PB0 选通 + PE8 复位）
  *
  * 与 WiFi 共用 USART2，靠 PB0 选通：PB0=1 选蓝牙（官方例程 ble.c:16）。
  * 模块默认串口接收是关的，复位后必须先发一包 >=30 字节的数据把它"敲醒"
  * （例程发 40 字节 "1234567890..."），之后才是双向透传。
  * AT 模式用 `+++` 进、`AT+EXIT` 出，透传期间不能进 AT（会吃掉用户数据）。
  */
#ifndef __BLE_H
#define __BLE_H

#include <stdint.h>
#include <stdbool.h>
#include "radiolink.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
  * 函    数：初始化蓝牙通道（只清状态，复位由 RadioLink 负责）
  */
void        Ble_Init(void);

/**
  * 函    数：非阻塞状态机：等模块起来 -> 唤醒 -> 等就绪 -> 透传收发
  */
void        Ble_Task(void);

/**
  * 函    数：是否已进入透传、可收发
  */
bool        Ble_Ready(void);

/**
  * 函    数：当前状态短名
  */
const char *Ble_StateStr(void);

/**
  * 函    数：透传发送（入队即返回，不等待模块应答）
  * 参    数：buf 数据；len 长度（<= 512）
  * 返 回 值：true = 已入队
  */
bool        Ble_Send(const uint8_t *buf, uint16_t len);

/**
  * 函    数：挂接收回调（透传模式下收到的都是用户数据）
  */
void        Ble_SetRxHandler(void (*cb)(const uint8_t *data, uint16_t len));

/**
  * 函    数：最近一次错误/回读说明
  */
const char *Ble_Info(void);

/**
  * 函    数：重新发送唤醒串（模块被重启后内部状态丢了，用它补救）
  */
void        Ble_Rewake(void);

/**
  * 函    数：下发一条 AT 命令（内部自动包 +++ / AT+EXIT）
  * 参    数：cmd 命令串，不带回车
  * 返 回 值：0 = 已入队
  */
int         Ble_AtCmd(const char *cmd);

/**
  * 函    数：最近一次 AT 命令的回读
  */
const char *Ble_LastReply(void);

/**
  * 函    数：纯软件自检（唤醒串长度、AT 队列边界）
  * 返 回 值：0 = 通过
  */
int         Ble_SelfTest(void);

extern const rl_driver_t RlDrv_Ble;

#ifdef __cplusplus
}
#endif

#endif /* __BLE_H */
