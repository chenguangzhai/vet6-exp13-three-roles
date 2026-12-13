/**
  * ZigBee（E18 模块，0x55 二进制帧 + ZCL 透传）
  *
  * 官方依据：实验 9-2 HARDWARE/ZIGBEE/zigbee.c（UTF-8 副本在 .tmp_ref_utf8/）
  * 串口：USART3（UART_LORA）115200，与 LoRa 共用一路，选通脚由 RadioLink 管。
  *
  * 帧格式（例程 zigbee.c:13、45~53、189~193、336~339）：
  *   0x55 | len | payload | chk
  *   payload = CmdType + CmdCode + CmdData；len = payload 长度 + 1（含 chk）
  *   chk = payload 全部字节异或（CmdType/CmdCode/CmdData，不含 0x55 和 len）
  *
  * 例程是「while 等应答 + 20 次重试 + delay_ms」的阻塞写法，本驱动改成
  * 「发命令 → 记时刻 → 每圈 Task 查超时重发」的非阻塞状态机。
  */
#ifndef __ZIGBEE_H
#define __ZIGBEE_H

#include <stdint.h>
#include <stdbool.h>
#include "uart_app.h"
#include "radiolink.h"

/* ==================== 现场配置 ==================== */

/* 模块挂在哪个逻辑串口：USART3(PD8/PD9) 115200，与 LoRa 二选一 */
#define ZIGBEE_UART_CH           UART_LORA

/* 默认设备角色：0 协调器 / 1 路由器 / 2 终端 / 3 休眠终端。
   只有协调器能开配网窗口，故默认 0；现场当节点用 CLI 改。 */
#define ZIGBEE_DEF_DEVTYPE       0U

/* 默认 PANID：新建网络时写进模块；已组网则以模块读回的为准 */
#define ZIGBEE_DEF_PANID         0x1A2B

/* 单帧用户数据上限（ZCL 帧头占 14 字节，模块 payload 上限 96） */
#define ZIGBEE_USER_MAX          64U

/* 发送队列深度（突发最多堆 8 帧，Task 里 20ms 一帧发出去） */
#define ZIGBEE_TXQ_DEPTH         8U

/* 目标短地址：0xFFFF = 广播（还没学到对端地址时用） */
#define ZIGBEE_ADDR_BCAST        0xFFFFU

/* 模块网络状态（读状态应答第 1 个数据字节，例程 zigbee.c:75~95） */
#define ZIGBEE_NET_JOINED        0x00U   /* 已稳定组网 */
#define ZIGBEE_NET_JOINING       0x22U   /* 正在搜索/加入网络 */
#define ZIGBEE_NET_NONE          0xFFU   /* 完全未组网 */

/* ==================== 接口 ==================== */

/**
  * 函    数：清状态并启动入网状态机（模块已复位完，这里再等 100ms 稳定）
  * 参    数：无
  * 返 回 值：无
  */
void Zigbee_Init(void);

/**
  * 函    数：非阻塞推进：收帧解析、命令超时重发、入网状态机、发送队列
  * 参    数：无
  * 返 回 值：无
  */
void Zigbee_Task(void);

/**
  * 函    数：是否已入网、可收发
  * 参    数：无
  * 返 回 值：true = 已组网且状态机到 ready
  */
bool Zigbee_Ready(void);

/**
  * 函    数：当前状态短串（idle/settle/status/devtype/panid/openjoin/join/ready）
  * 参    数：无
  * 返 回 值：静态字符串
  */
const char *Zigbee_StateStr(void);

/**
  * 函    数：发一帧用户数据（ZCL 单播/广播，非阻塞入队，Task 里 20ms 一帧发）
  * 参    数：buf 用户数据；len 长度，1~64 字节
  * 返 回 值：true = 已入队；false = 参数非法或队列满
  */
bool Zigbee_Send(const uint8_t *buf, uint16_t len);

/**
  * 函    数：挂接收回调（收到 0x82 ZCL 上报的用户数据时调用）
  * 参    数：cb 回调，data 只在回调内有效
  * 返 回 值：无
  */
void Zigbee_SetRxHandler(void (*cb)(const uint8_t *data, uint16_t len));

/**
  * 函    数：最近一次状态/错误摘要（CLI 用，不碰串口）
  * 参    数：无
  * 返 回 值：静态字符串
  */
const char *Zigbee_Info(void);

/**
  * 函    数：纯软件自检：组包、校验、解析往返、乱码重同步（不碰串口）
  * 参    数：无
  * 返 回 值：0 = 全过；非 0 = 第几项失败
  */
int Zigbee_SelfTest(void);

/* ---------- 扩展：给 CLI 用 ---------- */

/**
  * 函    数：设置设备角色（下次引导流程生效）
  * 参    数：type 0 协调器 / 1 路由器 / 2 终端 / 3 休眠终端
  * 返 回 值：无
  */
void Zigbee_SetDevType(uint8_t type);

/**
  * 函    数：设置期望 PANID（下次引导流程生效）
  * 参    数：panid 网络 PANID
  * 返 回 值：无
  */
void Zigbee_SetPanId(uint16_t panid);

/**
  * 函    数：当前生效 PANID（已组网取模块读回值，否则取期望值）
  * 参    数：无
  * 返 回 值：PANID
  */
uint16_t Zigbee_PanId(void);

/**
  * 函    数：网络状态原始字节 0x00 已组网 / 0x22 入网中 / 0xFF 未组网
  * 参    数：无
  * 返 回 值：模块上报的状态字节
  */
uint8_t Zigbee_NetState(void);

/**
  * 函    数：下发开配网命令（协调器有效，窗口期由模块固件决定）
  * 参    数：无
  * 返 回 值：0 已下发；-1 已有命令在等应答
  */
int Zigbee_OpenJoin(void);

/**
  * 函    数：退网（用读回的 PANID/信道组帧），成功后重新引导
  * 参    数：无
  * 返 回 值：0 已下发；-1 未组网（没有 PANID/信道可用）
  */
int Zigbee_LeaveNetwork(void);

/**
  * 函    数：设置目标短地址（0xFFFF 广播；收到上报会自动学对端地址）
  * 参    数：addr 目标短地址
  * 返 回 值：无
  */
void Zigbee_SetDstAddr(uint16_t addr);

/**
  * 函    数：当前目标短地址
  * 参    数：无
  * 返 回 值：目标短地址
  */
uint16_t Zigbee_DstAddr(void);

/* RadioLink 调度用 */
extern const rl_driver_t RlDrv_Zigbee;

#endif /* __ZIGBEE_H */
