/**
  * RS485 单总线仲裁层（UART5，9600 8N1，PC12=TX / PD2=RX）
  *
  * 为什么单独一层：
  *   官方实验 13 里同一条 RS485 总线上同时挂着 Modbus 从站（温湿度、光照、
  *   CO2、继电器…）和步进电机的私有 0xFA 协议。两者都是「发一帧 → 等一段
  *   应答」，如果各写各的状态机，就会出现两个模块同时往 UART5 写、把彼此的
  *   帧搅在一起，现象是随机的 CRC 错/NO RESP，极难定位。
  *   所以这里把「占用总线 → 发帧 → 收应答 → 释放」收成一个独占事务接口，
  *   上层（Modbus 主站、电机驱动）只能通过它发帧，任一时刻只有一个 owner。
  *
  * 判帧方式：
  *   不依赖串口 IDLE 中断，靠「最后一个字节之后再静默 T3.5」判一帧结束。
  *   9600 下规范 T3.5 约 4ms，这里取 20ms —— 过 USB-TTL 转换器时包间隔
  *   不可控，阈值太紧会把一帧切成两半。
  *
  * 半双工回声：
  *   A/B 差分线收发共用，发送期间接收端没静音就会把自己的请求听回来。
  *   发完立刻清一次接收缓冲，见 RS485_DISCARD_ECHO。
  */
#ifndef __RS485_BUS_H
#define __RS485_BUS_H

#include <stdint.h>
#include <stdbool.h>
#include "uart_app.h"

/* ==================== 现场配置 ==================== */

/* 总线挂在哪个逻辑通道。UART_RS485 = UART5(PC12/PD2)，9600。 */
#define RS485_BUS_CH            UART_RS485

/* 一帧结束判据：最后字节后再静默这么久 */
#define RS485_T35_MS            20U

/* 单次事务最长等应答时间（从发完最后一字节算起） */
#define RS485_TIMEOUT_MS        300U

/* 1 = 发完清一次接收缓冲，丢弃半双工回声（默认）。TTL 直连时可改 0。 */
#define RS485_DISCARD_ECHO      0

/* 应答最大长度：Modbus 0x03 读 32 个寄存器也不过 69 字节；电机应答很短 */
#define RS485_RX_MAX            80U

/* ==================== 返回值 ==================== */
#define RS485_RX_WAIT           (0)     /* 还没收完，继续 Poll */
#define RS485_RX_TIMEOUT        (-1)    /* 超时/收到半帧，事务失败 */
#define RS485_RX_BUSY           (-2)    /* 总线被别的 owner 占着 */

/* ==================== 总线占用者 ==================== */
typedef enum
{
    RS485_OWNER_NONE = 0,
    RS485_OWNER_MODBUS,     /* Modbus 主站（温湿度/继电器等） */
    RS485_OWNER_MOTOR,      /* 0xFA 步进电机私有协议 */
    RS485_OWNER_OTHER,
    RS485_OWNER_MAX         /* 边界值，不是合法 owner */
} rs485_owner_t;

/**
  * 函    数：总线层初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：必须在 Uart_Init() 之后调用；只清状态，不重配串口。
  */
void Rs485Bus_Init(void);

/**
  * 函    数：总线轮询（主循环每轮调用）
  * 参    数：无
  * 返 回 值：无
  * 说    明：把 UART5 收到的字节搬进内部缓冲、更新最后收字节时刻。
  *           不解析、不回调，解析由 owner 自己调 Rs485Bus_TakeResponse 做。
  */
void Rs485Bus_Poll(void);

/**
  * 函    数：申请总线独占
  * 参    数：owner 申请者
  * 返 回 值：true = 申请成功；false = 已被别人占用
  */
bool Rs485Bus_Acquire(rs485_owner_t owner);

/**
  * 函    数：释放总线
  * 参    数：owner 释放者（只有持有者能释放，传错无效）
  * 返 回 值：无
  */
void Rs485Bus_Release(rs485_owner_t owner);

/**
  * 函    数：当前持有者
  */
rs485_owner_t Rs485Bus_Owner(void);

/**
  * 函    数：总线是否空闲（可申请）
  */
bool Rs485Bus_IsFree(void);

/**
  * 函    数：在已持有总线的前提下发一帧并开启应答窗口
  * 参    数：tx/len 发送内容；timeout_ms 等应答超时（0 = 用 RS485_TIMEOUT_MS）
  * 返 回 值：true = 已发出，窗口已开；false = 没持有总线或参数非法
  * 说    明：内部先清空接收缓冲（旧残渣），写完再按 RS485_DISCARD_ECHO 清回声。
  */
bool Rs485Bus_Send(const uint8_t *tx, uint16_t len, uint16_t timeout_ms);

/**
  * 函    数：取应答帧
  * 参    数：buf/cap 输出缓冲与容量
  * 返 回 值：>0 帧长；RS485_RX_WAIT 继续等；RS485_RX_TIMEOUT 失败
  * 说    明：帧结束（静默 T3.5）或超时后返回一次即复位窗口；
  *           失败后调用方负责 Rs485Bus_Release。
  */
int16_t Rs485Bus_TakeResponse(uint8_t *buf, uint16_t cap);

/**
  * 函    数：事务是否还在等应答
  */
bool Rs485Bus_Waiting(void);

/**
  * 函    数：统计量（排查用）
  * 返 回 值：已丢弃的回显字节数 / 因环形缓冲满丢掉的字节数
  */
uint32_t Rs485Bus_DroppedEcho(void);
uint32_t Rs485Bus_Overflow(void);

#endif /* __RS485_BUS_H */
