/**
  * Modbus RTU 主站：单总线、多从站、0x03 读 / 0x10 写
  *
  * 与旧版的区别（2026-12-12 按官方实验 13 改造）：
  *   旧版固定一个从站 0x01、只读 0x0000，轮询写在状态机里；
  *   新版改成「设备表 + 统一轮询」：温湿度、光照、CO2、O2、气压、PM、继电器
  *   DI/DO 各占一个表项，每个表项有自己的地址/寄存器/数量/周期/解析回调。
  *
  * 帧格式（与官方 sensor.c / 任务书一致）：
  *   读 0x03：问 [addr][03][regH][regL][numH][numL][crcL][crcH]
  *            答 [addr][03][byteN][data…][crcL][crcH]
  *   写 0x10：问 [addr][10][regH][regL][numH][numL][byteN=2n][data…][crc]
  *            答 [addr][10][regH][regL][numH][numL][crcL][crcH]   （固定 8 字节）
  *   CRC16：多项式 0xA001（右移写法），初值 0xFFFF，低字节先发。
  *
  * 非阻塞：
  *   Modbus_Poll() 每轮主循环调一次。任一时刻只有一个事务在飞，
  *   事务之间的调度按设备表顺序 + 各自 period_ms；0x10 写请求插队优先。
  *
  * 总线归属：
  *   UART5 由 rs485_bus.c 统一仲裁，Modbus 只是一个 owner；
  *   电机 0xFA 协议抢到总线时 Modbus 自动让路，不会写坏对方的帧。
  */
#ifndef __MODBUS_RTU_H
#define __MODBUS_RTU_H

#include <stdint.h>
#include <stdbool.h>
#include "rs485_bus.h"

/* ==================== 现场配置 ==================== */

/* 1 = 编译 Modbus 主站；0 = 整段编成空函数 */
#define MB_ENABLE           1

/* 设备表容量。官方实验 13 全传感器 6 个 + 继电器 DI/DO 2 个 = 8，留余量 */
#define MB_DEV_MAX          10U

/* 应答缓冲：32 个寄存器 = 64 字节数据 + 5 字节头 = 69 */
#define MB_RESP_MAX         80U

/* 1 = 每帧成功后往日志口(USART1)打一行，现场排查用；定版可关 */
#define MB_DEBUG_PRINT      0

/* ==================== 返回码 ==================== */
#define MB_OK               0
#define MB_ERR_PARAM        (-1)
#define MB_ERR_TIMEOUT      (-2)
#define MB_ERR_CRC          (-3)    /* CRC/地址/功能码/长度不符 */
#define MB_ERR_EXCEPTION    (-4)    /* 从站回 0x83 + 错误码 */
#define MB_ERR_BUSY         (-5)    /* 总线被占，稍后再试 */

/* ==================== 读设备表项 ==================== */

/* 读成功回调：data 指向应答里的数据区（寄存器大端，len = count*2），
   在 Modbus_Poll() 上下文里同步调用，回调里不要再发起新事务。
   dev_idx 就是 Modbus_AddDevice 返回的索引。 */
typedef void (*mb_read_cb_t)(uint8_t dev_idx, const uint8_t *data, uint16_t len);

/* 写完成回调：ok = 从站按 0x10 正常应答 */
typedef void (*mb_write_cb_t)(bool ok);

typedef struct
{
    const char  *name;       /* 日志名：air/light/co2/o2/press/pm/relay_di/relay_do */
    uint8_t      addr;       /* 从站地址 */
    uint8_t      func;       /* 只支持 0x03 */
    uint16_t     reg;        /* 起始寄存器 */
    uint16_t     count;      /* 寄存器个数 */
    uint16_t     period_ms;  /* 轮询周期 */
    bool         enabled;    /* 上电是否启用 */
    mb_read_cb_t on_read;    /* 解析回调，可为 NULL（只记统计） */
} mb_read_dev_t;

/* ==================== 接口 ==================== */

/**
  * 函    数：Modbus 主站初始化
  * 返 回 值：MB_OK
  * 说    明：在 Uart_Init() / Rs485Bus_Init() 之后调用；只清状态与设备表。
  */
int Modbus_Init(void);

/**
  * 函    数：往设备表里加一个只读设备
  * 参    数：dev 表项（内部按值拷贝，调用方的结构体可以放在栈上）
  * 返 回 值：>=0 设备索引；<0 失败
  */
int Modbus_AddDevice(const mb_read_dev_t *dev);

/**
  * 函    数：启用/停用某设备（不删表项，只跳过轮询）
  */
void Modbus_SetEnabled(uint8_t dev_idx, bool en);

/**
  * 函    数：主站轮询
  * 说    明：非阻塞。同一时刻只有一个事务；0x10 写请求优先于读轮询。
  *           主循环每轮调用一次。
  */
void Modbus_Poll(void);

/**
  * 函    数：提交一次 0x10 写单个/多个寄存器
  * 参    数：addr 从站；reg 起始寄存器；vals/count 写入值（大端发送）
  *           cb 完成回调（可为 NULL）
  * 返 回 值：true = 已入队；false = 队列满或参数非法
  * 说    明：不阻塞。继电器 COM0~COM3 开关就走这里。
  */
bool Modbus_WriteRegs(uint8_t addr, uint16_t reg, const uint16_t *vals,
                      uint16_t count, mb_write_cb_t cb);

/**
  * 函    数：总线/事务是否忙（CLI 里用来提示"总线忙"）
  */
bool Modbus_Busy(void);

/**
  * 函    数：取某设备的成功/失败计数
  */
void Modbus_DevStats(uint8_t dev_idx, uint32_t *ok, uint32_t *err);

/**
  * 函    数：CRC16（0xA001 右移写法）
  */
uint16_t Modbus_CRC16(const uint8_t *buf, uint16_t len);

/**
  * 函    数：组 0x03 请求帧
  * 返 回 值：帧长，固定 8
  */
uint16_t Modbus_BuildReadReq(uint8_t *buf, uint8_t addr, uint16_t reg, uint16_t num);

/**
  * 函    数：组 0x10 请求帧
  * 参    数：buf 至少 9 + 2*count 字节
  * 返 回 值：帧长 = 9 + 2*count
  */
uint16_t Modbus_BuildWriteReq(uint8_t *buf, uint8_t addr, uint16_t reg,
                              const uint16_t *vals, uint16_t count);

/**
  * 函    数：校验并解 0x03 应答
  * 参    数：rsp/n 应答帧；addr 期望从站；count 期望寄存器数；
  *           data/dlen 输出数据区指针与长度
  * 返 回 值：MB_OK / MB_ERR_*
  * 说    明：纯函数，自检和运行时共用。
  */
int Modbus_ParseRead(const uint8_t *rsp, uint16_t n, uint8_t addr,
                     uint16_t count, const uint8_t **data, uint16_t *dlen);

/**
  * 函    数：校验 0x10 应答（地址/功能码/起始寄存器/数量/CRC）
  */
int Modbus_ParseWrite(const uint8_t *rsp, uint16_t n, uint8_t addr,
                      uint16_t reg, uint16_t count);

/**
  * 函    数：把返回码转成短字符串（NO RESP / CRC/FRAME / EXCEPTION …）
  */
const char *Modbus_ErrStr(int code);

/**
  * 函    数：用官方 8 条请求帧逐字节自检（不碰串口）
  * 返 回 值：0 = 全过；非 0 = 第几项失败（编号见 modbus_rtu.c）
  * 说    明：覆盖 6 条传感器读帧 + 继电器 DI/DO 读帧 + COM0 写帧。
  */
int Modbus_SelfTest(void);

#endif /* __MODBUS_RTU_H */