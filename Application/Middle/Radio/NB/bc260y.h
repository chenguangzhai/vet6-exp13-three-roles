/**
  * NB-IoT（移远 BC260Y）MQTT 后端
  *
  * 串口：UART_4G = UART4(PC10/PC11) 115200，与 4G(EC600M) 共用一路，靠 PB2 选通，
  *       选通/复位由 RadioLink 负责，本驱动不碰。
  * 协议：Quectel BC260Y AT + QMT 系列 MQTT 指令（按公开 AT 手册通用口径，
  *       未实物验证的条目在 .c 里逐条标「待实物核对」）。
  *
  * 现场要改的只有下面这组宏：占位值，比赛平台参数自己填，不要把真实账号写进源码。
  */
#ifndef __BC260Y_H
#define __BC260Y_H

#include <stdint.h>
#include <stdbool.h>

#include "radiolink.h"   /* rl_driver_t */
#include "uart_app.h"    /* UART_4G */

/* ==================== 现场参数（占位值，比赛平台自己填）==================== */

/* NB 挂哪个串口：UART_4G = UART4(PC10/PC11) 115200 */
#define NB_UART_CH              UART_4G

/* 接入点：移动 CMNET / 联通 UNINET / 电信 CTNET，现场按卡改 */
#define NB_APN                  "CMNET"

/* MQTT 服务器（现场按比赛平台填） */
#define NB_MQTT_HOST            "nb.example.com"     /* 现场按比赛平台填 */
#define NB_MQTT_PORT            "1883"               /* 现场按比赛平台填 */
#define NB_MQTT_CLIENT_ID       "your-clientid"      /* 现场按比赛平台填 */
#define NB_MQTT_USER            "your-user"          /* 现场按比赛平台填 */
#define NB_MQTT_PASS            "your-pass"          /* 现场按比赛平台填 */
#define NB_MQTT_PUB_TOPIC       "your/up/topic"      /* 现场按比赛平台填 */
#define NB_MQTT_SUB_TOPIC       "your/down/topic"    /* 现场按比赛平台填 */

/* ==================== 缓冲与队列 ==================== */

#define NB_FRAME_MAX            512U   /* 单帧上限（契约要求 <= 512B） */
#define NB_PUB_DEPTH            4U     /* 发送队列深度（契约要求 >= 4） */
#define NB_RX_MAX               256U   /* 下行 payload 上限 */

/* 断链后等多久重新握手 */
#define NB_RECONNECT_MS         5000U

/**
  * 函    数：初始化：清状态、清 UART4 收缓冲、启动 AT 状态机
  * 注    意：模块已由 RadioLink 复位完，这里只再等 500ms 稳定；不调 Board_ModuleReset
  */
void Nb_Init(void);

/**
  * 函    数：周期任务：取字节拆行、认 URC、推进 AT 状态机、发队列（非阻塞）
  */
void Nb_Task(void);

/**
  * 函    数：是否已连上 MQTT（QMTOPEN/QMTCONN/QMTSUB 全过，可发布）
  */
bool Nb_Ready(void);

/**
  * 函    数：当前状态短串（CLI 显示），如 "at" / "cereg" / "mtconn" / "ready"
  */
const char *Nb_StateStr(void);

/**
  * 函    数：发一帧用户数据到上行 topic（非阻塞入队）
  * 参    数：buf 数据；len 长度（1..512）
  * 返 回 值：true = 已入队；false = 未就绪/超长/队列满
  */
bool Nb_Send(const uint8_t *buf, uint16_t len);

/**
  * 函    数：挂下行回调（+QMTRECV 拆出 payload 后在 Nb_Task 上下文调用）
  */
void Nb_SetRxHandler(void (*cb)(const uint8_t *data, uint16_t len));

/**
  * 函    数：最近一次模块回读/错误说明（固件版本、信号、IP 或错误原因）
  */
const char *Nb_Info(void);

/**
  * 函    数：自检：AT 组包文本、URC 解析、发布两步中间态、JSON 组包（不碰串口）
  * 返 回 值：0 = 全过；1..5 = 第几项失败
  */
int Nb_SelfTest(void);

/* ==================== 扩展接口（CLI 用）==================== */

/**
  * 函    数：直接发一段 JSON 到上行 topic（非阻塞入队）
  * 返 回 值：true = 已入队
  */
int Nb_Publish(const char *json);

/**
  * 函    数：查询到的本地 IP（未拿到时返回 "0.0.0.0"）
  */
const char *Nb_IpAddr(void);

/**
  * 函    数：信号强度
  * 返 回 值：0..31（越大越好）；-1 = 未知/还没查到
  */
int Nb_SignalCsq(void);

/* 给 RadioLink 的驱动表项（只在这里声明，定义在 bc260y.c） */
extern const rl_driver_t RlDrv_Nb;

#endif /* __BC260Y_H */
