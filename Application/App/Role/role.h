/**
  * 角色层：采集节点 / 电机节点 / 网关 三选一（编译期）
  *
  * 官方实验 12/13 是同一份节点工程用 NODE_1 / NODE_2 切换角色，
  * 网关是独立工程。本工程合成一份代码，用 APP_ROLE_* 三选一：
  *
  *   采集节点 NODE1：RS485 温湿度 + PC0 光照 + PC1 烟雾 → LoRa255 上报 JSON（5s）
  *   电机节点 NODE2：LoRa255 收 {"cmd":"motor","value":"x"} → 0xFA 步进电机 → 状态回报
  *   网关 GATEWAY  ：LoRa255 收节点 JSON → 4G/MQTT 上云；下行 led/com0/motor 分发
  *
  * 分工：
  *   main.c 只负责 HAL 初始化 + 调 Role_Init()/Role_Task()；
  *   Role 决定初始化哪些模块、跑哪些周期任务、怎么处理下行；
  *   EN_xxx 只作为单模块调试开关，不再承担角色选择。
  */
#ifndef __ROLE_H
#define __ROLE_H

#include <stdint.h>
#include <stdbool.h>

/* ==================== 角色选择（三选一，只能有一个为 1）==================== */
/* 默认角色：采集节点。
   想编另一角色，不用改这里，编译时加：
       -DAPP_ROLE_NODE1=0 -DAPP_ROLE_NODE2=1        （电机节点）
       -DAPP_ROLE_NODE1=0 -DAPP_ROLE_GATEWAY=1      （网关）
   三者的和必须恰好为 1，否则下面 #error。 */
#ifndef APP_ROLE_NODE1
#define APP_ROLE_NODE1      1
#endif
#ifndef APP_ROLE_NODE2
#define APP_ROLE_NODE2      0
#endif
#ifndef APP_ROLE_GATEWAY
#define APP_ROLE_GATEWAY    0
#endif

#if (APP_ROLE_NODE1 + APP_ROLE_NODE2 + APP_ROLE_GATEWAY) != 1
#error "APP_ROLE_NODE1 / APP_ROLE_NODE2 / APP_ROLE_GATEWAY 必须恰好有一个为 1"
#endif

/* 周期 */
#define ROLE_NODE_REPORT_MS     5000U   /* 采集节点上报周期（官方 5s） */
#define ROLE_MOTOR_REPORT_MS    5000U   /* 电机节点状态回报周期 */
#define ROLE_GATEWAY_PUB_MS     5000U   /* 网关发布周期兜底 */

/**
  * 函    数：按角色初始化各模块（main 的 USER CODE BEGIN 2 里调用）
  */
void Role_Init(void);

/**
  * 函    数：按角色跑周期任务（主循环每轮调用）
  */
void Role_Task(void);

/**
  * 函    数：LoRa 收到一帧 JSON（由 lora.c 回调）
  */
void Role_OnLoRaRx(const char *json, uint16_t len);

/**
  * 函    数：4G/MQTT 收到平台下行 JSON（由 cell.c 回调）
  */
void Role_OnMqttDownlink(const char *json);

/**
  * 函    数：ADC 按键事件（电机节点用；其他角色忽略）
  */
void Role_OnAdcKey(uint8_t key_code);

/**
  * 函    数：角色名（"NODE1" / "NODE2" / "GATEWAY"）
  */
const char *Role_Name(void);

/**
  * 函    数：打印当前角色、模块开关、各模块状态（CLI `role` 命令）
  */
void Role_Print(void);

/**
  * 函    数：角色自检：角色宏唯一性、各模块自检结果汇总
  * 返 回 值：0 = 全过；非 0 = 失败项编号
  */
int Role_SelfTest(void);

#endif /* __ROLE_H */