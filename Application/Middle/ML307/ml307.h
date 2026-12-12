/**
  * 4G 层（ML307C-DL-CN / 中移物联）：USART1 接收 + AT 指令 + MQTT 上行
  *
  * ================== 引脚与串口 ==================
  *   USART1（PA9 = TX / PA10 = RX），115200 8N1，接 ML307C 的 UART。
  *   ⚠ 接线方向：板子 PA9(TX) → 模块 RXD；板子 PA10(RX) → 模块 TXD；GND 必须共地。
  *   ⚠ 模块裸板是 3.8V 供电（峰值几百 mA，Cat.1 发射瞬间别从板 3.3V 取电）；
  *     若模块 IO 是 1.8V 电平，PA9/PA10 直连前要先确认，别硬接。
  *   为什么用 USART1：这块板原先 USART1 跑 LoRa（9600）。4G 验收期间
  *   LoRa 先停用（lora.h 的 LORA_ENABLE=0 + 拔掉 LoRa 模块线），
  *   验收通过后再把 LoRa 挪到 UART5（PC12/PD2），本文件不用改串口配置。
  *
  * ================== 为什么用 DMA 而不是中断 ==================
  *   USART1 的 DMA1_Channel5 环形接收是 CubeMX 按 .ioc 配好的、LoRa 已跑通，
  *   uart_app 的 UART_Network 通道直接可用，不必再写一套 1 字节中断
  *   （wifi.c 当初用中断是因为 UART5_RX 的 DMA 通道没把握，这里没这个顾虑）。
  *   本文件只从 UART_Network 的环形缓冲里取字节、自己攒行，不改 .ioc。
  *
  * ================== 本文件的分工 ==================
  *   和 wifi.c 同一个骨架：串口字节 → 攒行 → 按行认 OK/ERROR/URC → 状态机推进；
  *   往上多做一步 MQTT 接入和 JSON 组包。温湿度取 Modbus 实测值（首帧前用兜底），
  *   光照板上没有传感器，发固定占位值。
  */
#ifndef __ML307_H
#define __ML307_H

#include <stdint.h>
#include "stdbool.h"
#include "uart_app.h"

/* ================== 测试参数（验收用，和 WiFi 上填的保持一套） ================== */
#define ML307_SERVER          "111.230.92.227"   /* 测试服务器 IP */
#define ML307_PORT            1883U               /* MQTT TCP 端口 */
#define ML307_CLIENT_ID       "team_1_1"          /* 客户端 ID（网页按这个认设备） */
#define ML307_USER            "admin"
#define ML307_PASS            "admin123"
#define ML307_TOPIC_UP        "4G_team_1_1"       /* 上行主题 */
#define ML307_TOPIC_DOWN      "Clinet_team_1_1"   /* 下行主题（网页/任务书拼写） */
#define ML307_TOPIC_DOWN_ALT  "Client_team_1_1"   /* 另一种拼写，两个都订，省得漏 */
#define ML307_SOCKET_ID       1U                  /* AT+MQTTxxx 的 <id>，固定 1 */

#define ML307_REPORT_MS       2000U               /* MQTT 上报周期 */
#define ML307_UART_CH         UART_4G             /* UART4 PC10/PC11，115200 */

/* ================== 上报数值口径（2026-12-11 真数据替换演示值） ==================
 * 温湿度：优先取 Modbus 实测值；下面两个只是「上电后还没收到第一帧」的兜底，
 *         数值沿用旧演示值，不是真读数。
 * 光照：板上没有光照传感器，恒发占位值 520，非真实读数（别当故障排查）。
 */
#define ML307_FALLBACK_TEMP_X10  265              /* 兜底 26.5℃，x10 避免浮点 */
#define ML307_FALLBACK_HUMI_X10  600U             /* 兜底 60.0%RH */
#define ML307_LUX_PLACEHOLDER    520U             /* 占位 520 lux（无光照传感器） */

#define ML307_LOG_EN          1U                  /* 1 = 每行 AT 收发都 printf，调试用 */

typedef enum
{
  ML307_ST_IDLE = 0,      /* 上电等模块起来（裸模块上电，不控 PWRKEY） */
  ML307_ST_PROBE,         /* 发 AT 探活，等 OK */
  ML307_ST_SIM,           /* AT+CPIN? 查卡 */
  ML307_ST_CFUN,          /* AT+CFUN=1 打开射频，接着 AT+CEREG=2 */
  ML307_ST_CEREG,         /* 等注网（stat 1/5） */
  ML307_ST_PDP,           /* 等 MIPCALL 拿到 IP */
  ML307_ST_MQTT_CFG,      /* 逐条下发 MQTTCFG（clean/keepalive/pingreq/encoding） */
  ML307_ST_MQTT_CONN,     /* AT+MQTTCONN，等 +MQTTURC "conn" 成功 */
  ML307_ST_MQTT_SUB,      /* 订阅下行主题 */
  ML307_ST_READY,         /* 链路通，按周期发 JSON */
  ML307_ST_FAIL           /* 某步多次失败：等 5s 从探活重来 */
} ml307_state_t;

/**
  * 函    数：初始化（只做本地状态清零 + 清干净 USART1 收队列，不控模块电源）
  * 注    意：必须在 Uart_Init() 之后调用（即 main 的 USER CODE 2 里）。
  */
void Ml307_Init(void);

/**
  * 函    数：主循环轮询（攒行、状态机推进、周期上报）
  * 注    意：非阻塞，每圈调一次即可；内部每步 AT 都是发完等回，不 delay 死等。
  */
void Ml307_Task(void);

ml307_state_t Ml307_State(void);
const char   *Ml307_StateStr(void);
bool          Ml307_Ready(void);
uint32_t      Ml307_OkCount(void);
uint32_t      Ml307_ErrCount(void);
uint32_t      Ml307_PubCount(void);

/**
  * 函    数：打印一行状态（CLI 的 ml307 命令用）
  */
void Ml307_PrintStat(void);

/**
  * 函    数：立即发一条上报 JSON（真值/兜底，READY 且没有正在发的包时才生效）
  * 返 回 值：true = 已排上；false = 当前没就绪/上一包还没发完
  */
bool Ml307_PublishDemo(void);

/**
  * 函    数：往模块发一行（自动补 "\\r\\n"），给 CLI 的 at 透传用
  * 参    数：s 要发的指令，如 "AT" 或 "AT+CEREG?"
  * 返 回 值：实际发出的字节数，0 = 参数非法或串口忙
  * 注    意：状态机正在等某步响应时发透传指令，可能被当成那步的响应，
  *         调试最好等链路 READY 再用（或直接用 USB-TTL 单独调模块）。
  */
uint16_t Ml307_SendLine(const char *s);

#endif /* __ML307_H */