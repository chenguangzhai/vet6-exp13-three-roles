/**
  * WiFi 驱动（ESP-12F / ESP8266 AT 固件）：STA 透传客户端 或 AP TCP 服务器
  *
  * ==================== 两种工作模式（ESP12_MODE_AP 选择） ====================
  *   STA（默认 0）：板子连路由器/热点，向服务器建 TCP 后进透传
  *       AT → AT+CWMODE=1 → AT+CWJAP="ssid","pwd" → AT+CIPMUX=0
  *       → AT+CIPSTART="TCP","ip",port → AT+CIPMODE=1 → AT+CIPSEND → 透传
  *       透传后串口收到的每个字节都是用户数据，发送就是往串口写。
  *   AP（1）：板子起热点 + TCP 服务器（网关角色，手机/节点连上来）
  *       AT → AT+CWMODE=2 → AT+CWSAP="ssid","pwd",ch,ecn → AT+CIPMUX=1
  *       → AT+CIPSERVER=1,port → 等 n,CONNECT → 就绪
  *       非透传：收 +IPD,<link>,<len>:<data> 由驱动拆包，发 AT+CIPSEND=<link>,<len>。
  *
  * ==================== 现场必须改的占位（不要写真实密码进仓库） ====================
  *   ESP12_STA_SSID / ESP12_STA_PWD                 路由器 SSID 与密码
  *   ESP12_TCP_SERVER_IP / ESP12_TCP_SERVER_PORT    服务器地址与端口
  *   AP 模式改 ESP12_AP_SSID / ESP12_AP_PWD / ESP12_TCP_PORT
  *   例程原值是 "ESP_AP01"/"12345678"/"192.168.4.1":8080，本文件一律换成占位串；
  *   上线前用 CLI 看 Esp12_StateStr() 到 "ready" 才算通。
  *
  * ==================== 与例程的关系 ====================
  *   AT 命令顺序、+IPD 拆包格式、+++ 退出透传抄自实验 7-2 esp12.c；
  *   例程「发一条 AT 就 while 等 OK」的写法全部改成
  *   发命令 → 记时刻 → 每圈查 Timer_Timeout 的状态机，Task 单次 < 2ms。
  */
#ifndef __ESP12_H
#define __ESP12_H

#include <stdint.h>
#include <stdbool.h>
#include "uart_app.h"       /* UART_WIFI */
#include "radiolink.h"      /* rl_driver_t：导出 RlDrv_Wifi */

/* ==================== 编译开关 ==================== */

/* 1 = AP 热点 + TCP 服务器（网关）；0 = STA 客户端 + 透传（默认） */
#define ESP12_MODE_AP       0

/* 1 = 收发都往 USART1 打日志，现场排查用；定版可关 */
#define ESP12_LOG_EN        1

/* USART2(PA2/PA3) 115200，与蓝牙共用一路；选通/复位由 RadioLink 负责 */
#define ESP12_UART_CH       UART_WIFI

/* ==================== STA 参数（现场必改） ==================== */
#define ESP12_STA_SSID      "your-ssid"         /* TODO 现场改成路由器/热点名 */
#define ESP12_STA_PWD       "your-password"     /* TODO 现场改成实际密码 */
#define ESP12_TCP_SERVER_IP "192.168.4.2"       /* TODO 现场改成服务器 IP */
#define ESP12_TCP_SERVER_PORT 8080U             /* TODO 现场改成服务器端口 */

/* ==================== AP 参数（现场必改） ==================== */
#define ESP12_AP_SSID       "your-ap-ssid"      /* TODO 热点名 */
#define ESP12_AP_PWD        "your-password"     /* TODO 热点密码，至少 8 位 */
#define ESP12_AP_CHANNEL    1U                  /* 1..13 */
#define ESP12_AP_ENC        3U                  /* 0=OPEN 3=WPA2_PSK */
#define ESP12_TCP_PORT      8080U               /* 本机 TCP 服务器端口 */

/* ==================== 缓冲与队列 ==================== */

#define ESP12_TXQ_DEPTH     4U      /* 发送队列深度，满则 Esp12_Send 返回 false */
#define ESP12_FRAME_MAX     512U    /* 单帧上限（字节） */
#define ESP12_RX_CHUNK      64U     /* 单次 Task 最多从串口搬多少字节 */
#define ESP12_TX_CHUNK      16U     /* 一次写串口的片长，115200 下约 1.4ms */
#define ESP12_LINE_MAX      128U    /* 单行 AT 应答上限 */
#define ESP12_CMD_MAX       128U    /* 单条 AT 指令上限 */
#define ESP12_INFO_MAX      96U     /* Esp12_Info() 缓冲 */

/* ==================== 对外接口 ==================== */

/**
  * 函    数：清状态并启动 AT 状态机（模块已由 RadioLink 复位完，这里再等 800ms 稳定）
  * 参    数：无
  * 返 回 值：无
  * 注    意：不在这里等模块，800ms 由 Esp12_Task 一圈一圈数过去。
  */
void Esp12_Init(void);

/**
  * 函    数：非阻塞推进（读有限字节 + 走一步状态机 + 发队首帧），每圈调一次
  * 参    数：无
  * 返 回 值：无
  * 注    意：单次调用 < 2ms：串口读最多 ESP12_RX_CHUNK，写最多 ESP12_TX_CHUNK。
  */
void Esp12_Task(void);

/**
  * 函    数：链路是否已可收发（透传就绪，或 AP 模式已等到客户端连入）
  * 参    数：无
  * 返 回 值：true = 可收发
  */
bool Esp12_Ready(void);

/**
  * 函    数：当前步骤短名（"idle"/"settle"/"at"/"mode"/"join"/"mux"/"link"/"peer"/"to_tp"/"ready"/"atopen"/"exit_tp"/"fail"）
  * 参    数：无
  * 返 回 值：静态字符串，不释放
  */
const char *Esp12_StateStr(void);

/**
  * 函    数：发一段用户数据（只入队，不等模块应答）
  * 参    数：buf 数据；len 长度（1..ESP12_FRAME_MAX）
  * 返 回 值：true = 已入队；false = 未就绪 / 长度非法 / 队列满（队列满会记 Info）
  */
bool Esp12_Send(const uint8_t *buf, uint16_t len);

/**
  * 函    数：挂收到用户数据的回调（在 Esp12_Task 上下文里调用）
  * 参    数：cb 回调，NULL = 注销
  * 返 回 值：无
  */
void Esp12_SetRxHandler(void (*cb)(const uint8_t *data, uint16_t len));

/**
  * 函    数：最近一次模块回读/错误说明（CLI 的 wifi 命令看它）
  * 参    数：无
  * 返 回 值：静态字符串；没发生过错误时是最后一次回读的行
  */
const char *Esp12_Info(void);

/**
  * 函    数：纯软件自检：+IPD 头解析、CIPSEND 命令行、发送队列（不碰串口）
  * 参    数：无
  * 返 回 值：0 = 全过；1..3 = +IPD 解析失败；4 = 非法头未拒绝；5 = CIPSEND 组包错；
  *           6 = 队列深度/满队行为错；7 = 状态串为空
  */
int Esp12_SelfTest(void);

/**
  * 函    数：透传数据直通日志开关（打开后收到什么就往 USART1 打十六进制）
  * 参    数：on true = 开
  * 返 回 值：true = 已设置
  */
bool Esp12_SetEcho(bool on);

/**
  * 函    数：请求退出透传（仅 CLI 主动调用；走 静默1s → "+++" → 静默1s → AT+CIPMODE=0）
  * 参    数：无
  * 返 回 值：true = 已受理，随后状态变 atopen；false = 当前不是透传就绪（STA 才有）
  * 注    意：正常业务流程不要反复进出，透传模式一直保持即可。
  */
bool Esp12_ExitTransparent(void);

/**
  * 函    数：请求重进透传（退出透传后 CLI 用；走 AT+CIPMODE=1 + AT+CIPSEND）
  * 参    数：无
  * 返 回 值：true = 已受理；false = 当前不在 atopen
  */
bool Esp12_EnterTransparent(void);

/* RadioLink 驱动表：由 radiolink.c 统一启停 */
extern const rl_driver_t RlDrv_Wifi;

#endif /* __ESP12_H */
