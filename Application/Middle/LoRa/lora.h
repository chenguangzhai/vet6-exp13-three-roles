/**
  * LoRa255（E22-400T22D 兼容 255mesh 固件）配置 + JSON 透传
  *
  * 官方依据：节点/网关工程 HARDWARE/LORA/lora.c、Lora.h（实验 10、实验 13）
  *
  * 与旧版（2026-12-11 之前的 E22 透传 + $D ASCII 帧）的区别：
  *   1. 上电先按官方 8 条二进制配置帧初始化模块（ATWR/ATCI），不是直接透传；
  *   2. 业务数据一律 JSON（官方实验 13 的格式），不再有 $D/$PING 自定义帧；
  *   3. 配置帧与业务帧分离：配置阶段收到的回显不送业务解析。
  *
  * 官方配置帧（逐字节照抄，校验和/差异见方案 §7.8 / §12.3）：
  *   ATWR 网络 ID  41 54 57 52 05 12 00 00 00 0D    ← 节点版 000000、网关版 000001
  *   ATWR 频段     41 54 57 52 03 2E 00 0D
  *   ATWR 信道     41 54 57 52 03 04 07 0D
  *   ATWR 速率     41 54 57 52 03 3E 00 0D
  *   ATWR 功率     41 54 57 52 03 00 1B 0D          ← 与下一条完全相同，官方文档疑点
  *   ATWR 功能状态 41 54 57 52 03 00 1B 0D
  *   ATWR 回环次数 41 54 57 52 03 1D FF 0D
  *   ATCI 读信息   41 54 43 49 0D
  *
  * 接口设计与官方一致：Module_send_data_MESH() 本质就是串口透传，
  * 组包/解析在业务层（role.c + json_util.c）做。
  */
#ifndef __LORA_H
#define __LORA_H

#include <stdint.h>
#include <stdbool.h>
#include "uart_app.h"
#include "role.h"   /* 只为 APP_ROLE_*：决定 LoRa 网络 ID（节点 000000 / 网关 000001） */

/* ==================== 现场配置 ==================== */

/* 1 = 启用；0 = 整段编成空函数 */
#define LORA_ENABLE         1

/* USART3(PD8/PD9) 115200，经 SGM3157 与 WiFi/BLE 共用一路，板上选通 */
#define LORA_UART_CH        UART_LORA

/* 统一网络 ID：以官方字节为准，节点版与网关版都是 0x000000
   （网关版源码注释写 "000001"，但字节 05 12 00 00 00 与节点版完全相同，
     注释与实现不一致，取能对上字节的那个）。烧录后用 CLI `lora info` 读回确认。 */
#define LORA_NETWORK_ID     0x000000UL

/* 功率/功能状态帧第 7 字节：官方节点版 = 0x18，网关版 = 0x1B。
   该字节 = 功率(b5) + 中继(b4) + 串口(b3) + 休眠(b2) + bit1 + Mesh 角色(b0)，
   b0=1 表示 Mesh_Gateway —— 采集节点必须用 0x18，否则会被配成网关模式。 */
#if APP_ROLE_GATEWAY
#define LORA_PWR_BYTE       0x1B
#else
#define LORA_PWR_BYTE       0x18
#endif

/* 业务 JSON 最大长度（{"Temp":"-12.3","Hum":"100.0","ILL":"200000","SMOKE":"10000"} ≈ 60B） */
#define LORA_JSON_MAX       160U

/* 判一帧 JSON 结束：最后字节后再静默这么久。
   官方是 200ms 静默（usart.c 的 Count_Timer3），这里对齐；30ms 时两个节点
   5s 同拍容易把两帧粘成 {...}{...}，虽然首尾判定仍能过，但边界帧会丢。 */
#define LORA_RX_GAP_MS      200U

/* 两条发送之间的最小间隔 */
#define LORA_TX_GAP_MS      100U

/* 配置帧间隔（官方用 delay 600ms，这里非阻塞排队） */
#define LORA_CFG_GAP_MS     200U

/* 1 = 打收发日志（USART1），现场排查用；定版可关 */
#define LORA_LOG_EN         1

typedef enum
{
    LORA_ST_IDLE = 0,
    LORA_ST_CONFIG,     /* 正在按序发配置帧 */
    LORA_ST_INFO,       /* 发 ATCI、等模块信息 */
    LORA_ST_READY       /* 配置完成，业务透传 */
} lora_state_t;

/* 收到一帧 JSON 的回调（在 LoRa_Task 上下文；json 以 NUL 结尾） */
typedef void (*lora_rx_cb_t)(const char *json, uint16_t len);

/**
  * 函    数：初始化（只清状态；Uart_Init 之后调用）
  */
void LoRa_Init(void);

/**
  * 函    数：周期任务：推进配置状态机、收 JSON 帧、超时恢复
  */
void LoRa_Task(void);

/**
  * 函    数：是否已配置完成、可收发
  */
bool LoRa_Ready(void);

/**
  * 函    数：发一帧 JSON（非阻塞入队，自动补 0x0D 0x0A？不补：官方直接透传原文）
  * 返 回 值：true = 已入队
  */
bool LoRa_SendJson(const char *json);

/**
  * 函    数：发一条电机命令 {"cmd":"motor","value":"<value>"}
  */
bool LoRa_SendMotorCommand(const char *value);

/**
  * 函    数：设置收帧回调
  */
void LoRa_SetRxHandler(lora_rx_cb_t cb);

/**
  * 函    数：当前状态短字符串（CLI 显示）
  */
const char *LoRa_StateStr(void);

/**
  * 函    数：最近一次 ATCI 读回的信息（配置失败时看它）
  */
const char *LoRa_Info(void);

/**
  * 函    数：自检：配置帧长度/内容、ATCI 应答提取、JSON 帧拼装（不碰串口）
  * 返 回 值：0 = 全过；非 0 = 第几项失败
  */
int LoRa_SelfTest(void);

#endif /* __LORA_H */