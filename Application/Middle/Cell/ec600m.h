/**
  * EC600M 后端内部接口（只给 cell.c 用，不属于对外契约）
  *
  * 为什么单开一个头：
  *   Cell.h 是上层（角色任务 / CLI）看的唯一契约，里面只有 Cell_*；
  *   Ec600m_* 是「EC600M 这台模块怎么干活」的实现细节，换后端就不该看到它。
  *   cell.c 通过这个头做分发，其它文件不要 include。
  *
  * 与 cell.h 的分工：
  *   cell.h  —— 后端无关：状态枚举、MQTT 参数、队列/长度上限、重连间隔。
  *   ec600m.h—— 仅 EC600M：状态机推进、QMT 组包、+QMTRECV 解析、自检。
  */
#ifndef __EC600M_H
#define __EC600M_H

#include <stdint.h>
#include <stdbool.h>

#include "cell.h"       /* 复用 CELL_* 参数、cell_state_t、cell_downlink_cb_t */
#include "uart_app.h"   /* Uart_Write / Uart_Read / Uart_FlushRx 与 UART_4G */
#include "board.h"      /* Board_Millis / 非阻塞定时口径 */

/**
  * 函    数：初始化（清状态、清空 UART4 收队列；不控模块电源/复位脚）
  * 注    意：必须在 Uart_Init() 之后调用；上电时序由状态机 IDLE 段等出来。
  */
void Ec600m_Init(void);

/**
  * 函    数：周期任务：取串口字节 → 拆行 → 推进 AT 状态机 → 发发布队列
  * 注    意：非阻塞，主循环每圈调一次；单次只做「检查 + 发一条 + 推进一格」。
  */
void Ec600m_Task(void);

/** 是否已 READY（QMTOPEN/QMTCONN/QMTSUB 全部成功，可发布） */
bool Ec600m_Ready(void);

/** 发布一条 JSON：只入队（深度 3、单条上限 CELL_RX_JSON_MAX），不阻塞 */
bool Ec600m_Publish(const char *json);

/** 注册下行回调（+QMTRECV 解析出 payload 后在 Ec600m_Task 上下文调用） */
void Ec600m_SetDownlink(cell_downlink_cb_t cb);

/** 当前状态短字符串（CLI 显示用） */
const char *Ec600m_StateStr(void);

/** 发布统计：ok = 发布成功条数，err = 发布失败条数（含超长被拒） */
void Ec600m_Stats(uint32_t *ok, uint32_t *err);

/**
  * 函    数：自检（纯逻辑，不碰串口）
  * 内    容：QMT 组包文本（host/port/clientid/user/pass/topic 插入 + 行尾 CRLF）、
  *           发布两步的中间态迁移、+QMTRECV 行解析、转义还原、长度上限。
  * 返 回 值：0 = 全过；1..5 = 第几项失败
  */
int Ec600m_SelfTest(void);

#endif /* __EC600M_H */
