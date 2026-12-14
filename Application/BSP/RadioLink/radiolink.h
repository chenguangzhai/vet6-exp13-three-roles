/**
  * 串口链路调度：三条"二选一"串口当前归谁、切换时按序停/选通/复位/启动
  *
  * 板上三组模块共用同一路串口，靠一根 IO 选通（board_module.h）：
  *   USART2 ← WiFi(ESP-12F) / 蓝牙(RC6621A)     选通 PB0
  *   USART3 ← LoRa255      / ZigBee(E18)         选通 PB1
  *   UART4  ← 4G(EC600M)   / NB-IoT(BC260Y)      选通 PB2
  *
  * 同一槽位同一时刻只能有一个 owner，否则两个解析器抢同一串口缓冲。
  * LoRa 与 4G 是既有模块，这里只当"外部 owner"记账，不改它们的实现；
  * 新模块（WiFi/BLE/ZigBee/NB）实现 rl_driver_t，由本层统一启停。
  */
#ifndef __RADIOLINK_H
#define __RADIOLINK_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 槽位与模块 ==================== */

typedef enum
{
    RL_SLOT_WIFI_BLE = 0,     /* USART2 + PB0 */
    RL_SLOT_LORA_ZIGBEE,      /* USART3 + PB1 */
    RL_SLOT_4G_NB,            /* UART4  + PB2 */
    RL_SLOT_NUM
} rl_slot_t;

typedef enum
{
    RL_MOD_NONE = 0,
    RL_MOD_WIFI,
    RL_MOD_BLE,
    RL_MOD_LORA,
    RL_MOD_ZIGBEE,
    RL_MOD_4G,
    RL_MOD_NB
} rl_mod_t;

/* ==================== 编译期配置（改这里就能换模块，不用碰逻辑） ==================== */

/* ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★
 * ★  现场唯一需要改的开关：USART3 上挂的是 LoRa 还是 ZigBee
 * ★
 * ★    0 = LoRa   （255MESH 模块）
 * ★    1 = ZigBee （E18 模块）
 * ★
 * ★  改完必须重新编译 + 烧录。烧进去就固定，运行期不再切换、也不记忆。
 * ★  节点和网关两块板必须用同一个值，否则互相收不到。
 * ★
 * ★  想临时看当前是什么：串口敲 `link`，第一行 cfg 就是编译进去的值。
 * ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★ */
#ifndef LINK_USE_ZIGBEE
#define LINK_USE_ZIGBEE             0
#endif

/*
 * 每个槽位开机归谁。取值只能是本槽位的模块：
 *   RL_SLOT_WIFI_BLE     → RL_MOD_WIFI / RL_MOD_BLE / RL_MOD_NONE
 *   RL_SLOT_LORA_ZIGBEE  → RL_MOD_LORA / RL_MOD_ZIGBEE / RL_MOD_NONE
 *   RL_SLOT_4G_NB        → RL_MOD_4G / RL_MOD_NB / RL_MOD_NONE
 * 填 RL_MOD_NONE 表示"这条串口不归任何模块"：选通脚停在硬件默认位，谁也不收发。
 *   注意：4G/LoRa 槽填 NONE 会让既有角色的上报停（role.c 用 RadioLink_Active() 门控）。
 * 填成别的槽位的模块会被忽略（开机打印一行、link 状态里标 cfg broken），退回硬件默认。
 */
#ifndef RL_CFG_WIFI_BLE_SLOT
#define RL_CFG_WIFI_BLE_SLOT        RL_MOD_NONE     /* USART2：默认空着 */
#endif
#ifndef RL_CFG_LORA_ZIGBEE_SLOT
#  if LINK_USE_ZIGBEE
#    define RL_CFG_LORA_ZIGBEE_SLOT RL_MOD_ZIGBEE   /* USART3：ZigBee（由 LINK_USE_ZIGBEE 决定） */
#  else
#    define RL_CFG_LORA_ZIGBEE_SLOT RL_MOD_LORA     /* USART3：LoRa（由 LINK_USE_ZIGBEE 决定） */
#  endif
#endif
#ifndef RL_CFG_4G_NB_SLOT
#define RL_CFG_4G_NB_SLOT           RL_MOD_4G       /* UART4 ：默认 4G */
#endif

/* 复位脉冲宽度（ms），照官方例程填；某模块上电起不来先加大它 */
#define RL_CFG_RST_WIFI_MS          200U
#define RL_CFG_RST_BLE_MS           500U
#define RL_CFG_RST_LORA_MS          50U
#define RL_CFG_RST_ZIGBEE_MS        20U
#define RL_CFG_RST_4G_MS            50U
#define RL_CFG_RST_NB_MS            50U

/* 复位释放后到启动状态机的稳定时间（ms）；AT 状态反复失败就加大它 */
#define RL_CFG_SETTLE_MS            50U

/* 驱动接口：新模块各实现一份，RadioLink 只按这个调用 */
typedef struct
{
    const char *name;                              /* 小写短名，如 "wifi" */
    void        (*init)(void);                     /* 清状态并启动状态机（模块已复位完） */
    void        (*task)(void);                     /* 非阻塞推进 */
    bool        (*ready)(void);                    /* 可收发 */
    const char *(*state)(void);                    /* 短状态串 */
    bool        (*send)(const uint8_t *buf, uint16_t len);
    const char *(*info)(void);                     /* 最近一次回读/错误 */
} rl_driver_t;

/* ==================== 对外接口 ==================== */

/**
  * 函    数：初始化调度表（默认 owner：USART3=LoRa、UART4=4G、USART2=空）
  * 返 回 值：true = 成功
  */
bool RadioLink_Init(void);

/**
  * 函    数：切换到指定模块（非阻塞：先拨选通脚、拉复位脉冲，脉宽到点后再启动新模块）
  * 参    数：mod 目标模块
  * 返 回 值：true = 已受理（切换中或已就位）
  */
bool RadioLink_Select(rl_mod_t mod);

/**
  * 函    数：主循环任务：推进切换时序、驱动当前 owner
  */
void RadioLink_Task(void);

/**
  * 函    数：指定槽位当前归谁
  */
rl_mod_t RadioLink_Owner(rl_slot_t slot);

/**
  * 函    数：某模块此刻是否是该槽位的 owner（角色层用它决定要不要跑 LoRa_Task 等）
  */
bool RadioLink_Active(rl_mod_t mod);

/**
  * 函    数：模块当前是否已完成切换、可以收发
  */
bool RadioLink_Ready(rl_mod_t mod);

/**
  * 函    数：经当前 owner 发一段用户数据（LoRa 走串口直发，4G 走 MQTT 发布）
  * 返 回 值：true = 已交给驱动/已入队
  */
bool RadioLink_Send(rl_mod_t mod, const uint8_t *buf, uint16_t len);

/**
  * 函    数：挂接收回调（新模块直接挂到驱动；LoRa/4G 走各自已有的回调接口）
  */
void RadioLink_SetRxHandler(rl_mod_t mod, void (*cb)(const uint8_t *data, uint16_t len));

/**
  * 函    数：打印三个槽位的 owner/状态/驱动信息（CLI `link` / `link status`）
  */
void RadioLink_Status(void);

/**
  * 函    数：模块名（"wifi"/"ble"/"lora"/"zigbee"/"4g"/"nb"）
  */
const char *RadioLink_ModName(rl_mod_t mod);

/**
  * 函    数：把命令行里的模块名解析成枚举
  * 参    数：s 名字串；out 输出
  * 返 回 值：true = 认得
  */
bool RadioLink_ParseMod(const char *s, rl_mod_t *out);

/**
  * 函    数：自检：槽位映射、名字解析、各驱动纯软件自检
  * 返 回 值：0 = 全过
  */
int RadioLink_SelfTest(void);

#ifdef __cplusplus
}
#endif

#endif /* __RADIOLINK_H */
